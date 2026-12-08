//! Pure-Rust USB 3.0 transport for Bambu Lab S1 (`39ed:0004`) via `nusb` (native Linux usbfs).

use anyhow::{bail, Context, Result};
use futures_lite::future::{block_on, or};
use nusb::transfer::{Direction, EndpointType, RequestBuffer};
use std::future::Future;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex};
use std::task::{Context as TaskContext, Poll, Wake, Waker};
use std::thread::{self, JoinHandle, Thread};
use std::time::{Duration, Instant};

/// Upper bound for one bulk OUT transfer, so a wedged device cannot hang the caller forever.
const OUT_TIMEOUT: Duration = Duration::from_secs(2);
/// A reader stops after this many consecutive non-disconnect errors instead of spinning.
const MAX_CONSECUTIVE_ERRORS: u32 = 64;

pub const BAMBU_S1_VID: u16 = 0x39ED;
pub const BAMBU_S1_PID: u16 = 0x0004;

/// USB interface a packet arrived on or is sent to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Channel {
    Control,
    Event,
    Stream,
}

/// One enumerated USB device.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbDeviceSummary {
    pub vid: u16,
    pub pid: u16,
    pub bus: u8,
    pub address: u8,
    pub speed: String,
    pub manufacturer: String,
    pub product: String,
    pub serial: String,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct UsbEndpoints {
    pub ctrl_iface: u8,
    pub ctrl_ep_in: u8,
    pub ctrl_ep_out: u8,
    pub event_iface: u8,
    pub event_ep_in: u8,
    pub event_ep_out: u8,
    pub stream_iface: u8,
    pub stream_ep_in: u8,
}

/// List attached devices matching `vid`/`pid`. Zero matches any value.
pub fn enumerate_s1_devices(vid: u16, pid: u16) -> Result<Vec<UsbDeviceSummary>> {
    let mut out = Vec::new();
    for dev in nusb::list_devices().context("Failed to enumerate USB devices")? {
        if vid != 0 && dev.vendor_id() != vid {
            continue;
        }
        if pid != 0 && dev.product_id() != pid {
            continue;
        }
        out.push(UsbDeviceSummary {
            vid: dev.vendor_id(),
            pid: dev.product_id(),
            bus: dev.bus_number(),
            address: dev.device_address(),
            speed: format!("{:?}", dev.speed()),
            manufacturer: dev.manufacturer_string().unwrap_or("").to_string(),
            product: dev.product_string().unwrap_or("").to_string(),
            serial: dev.serial_number().unwrap_or("").to_string(),
        });
    }
    Ok(out)
}

/// Claims the three vendor interfaces and runs one reader thread per IN endpoint.
pub struct UsbTransport {
    ctrl_iface: nusb::Interface,
    event_iface: nusb::Interface,
    _stream_iface: nusb::Interface,
    pub endpoints: UsbEndpoints,
    pub description: String,
    pub serial: String,
    stop: async_channel::Sender<()>,
    tx_lock: Mutex<()>,
    threads: Vec<JoinHandle<()>>,
}

impl UsbTransport {
    pub fn open<F, L>(vid: u16, pid: u16, on_data: F, on_log: L) -> Result<Self>
    where
        F: Fn(Channel, &[u8]) + Send + Sync + 'static,
        L: Fn(String) + Send + Sync + 'static,
    {
        let dev_info = nusb::list_devices()
            .context("list_devices failed")?
            .find(|d| d.vendor_id() == vid && d.product_id() == pid)
            .with_context(|| format!("USB device {vid:04x}:{pid:04x} not found"))?;

        let serial = dev_info.serial_number().unwrap_or("unknown").to_string();
        let speed = format!("{:?}", dev_info.speed());
        let product = dev_info
            .product_string()
            .unwrap_or("Bambu Lab S1")
            .to_string();

        let device = dev_info.open().with_context(|| {
            format!("Failed to open USB {vid:04x}:{pid:04x} (check udev permissions)")
        })?;

        let cfg = device
            .active_configuration()
            .context("Failed to read active USB configuration")?;

        let mut eps = UsbEndpoints::default();
        let mut found_ctrl = false;
        let mut found_evt = false;
        let mut found_stream = false;

        for iface_group in cfg.interfaces() {
            let Some(alt) = iface_group.alt_settings().next() else {
                continue;
            };
            if alt.class() != 0xFF {
                continue;
            }
            let mut ep_in = 0u8;
            let mut ep_out = 0u8;
            for ep in alt.endpoints() {
                if ep.transfer_type() != EndpointType::Bulk {
                    continue;
                }
                match ep.direction() {
                    Direction::In => ep_in = ep.address(),
                    Direction::Out => ep_out = ep.address(),
                }
            }
            match alt.protocol() {
                0 => {
                    eps.ctrl_iface = alt.interface_number();
                    eps.ctrl_ep_in = ep_in;
                    eps.ctrl_ep_out = ep_out;
                    found_ctrl = true;
                }
                1 => {
                    eps.event_iface = alt.interface_number();
                    eps.event_ep_in = ep_in;
                    eps.event_ep_out = ep_out;
                    found_evt = true;
                }
                2 => {
                    eps.stream_iface = alt.interface_number();
                    eps.stream_ep_in = ep_in;
                    found_stream = true;
                }
                _ => {}
            }
        }

        if !found_ctrl || !found_evt || !found_stream {
            bail!(
                "Expected 3 vendor-specific interfaces (ctrl/event/stream), found ctrl={found_ctrl} evt={found_evt} stream={found_stream}"
            );
        }

        let ctrl_iface = device
            .claim_interface(eps.ctrl_iface)
            .with_context(|| format!("claim_interface({}) failed", eps.ctrl_iface))?;
        let event_iface = device
            .claim_interface(eps.event_iface)
            .with_context(|| format!("claim_interface({}) failed", eps.event_iface))?;
        let stream_iface = device
            .claim_interface(eps.stream_iface)
            .with_context(|| format!("claim_interface({}) failed", eps.stream_iface))?;

        let _ = ctrl_iface.set_alt_setting(0);
        let _ = event_iface.set_alt_setting(0);
        let _ = stream_iface.set_alt_setting(0);

        let desc = format!(
            "USB {vid:04x}:{pid:04x} {product} [{speed}] SN:{serial} (ctrl:{:02x}/{:02x} evt:{:02x}/{:02x} stream:{:02x})",
            eps.ctrl_ep_in, eps.ctrl_ep_out, eps.event_ep_in, eps.event_ep_out, eps.stream_ep_in
        );
        on_log(format!("Connected: {desc}"));

        let (stop, stopped) = async_channel::bounded::<()>(1);
        let on_data = Arc::new(on_data);
        let on_log = Arc::new(on_log);
        let mut threads = Vec::new();

        // Spawn reader threads using nusb BulkInQueue (multiple queued URBs for high-throughput USB 3.0!)
        let spawn_reader = |iface: nusb::Interface,
                            ch: Channel,
                            ep: u8,
                            buf_sz: usize,
                            queue_depth: usize,
                            stopped: async_channel::Receiver<()>,
                            on_data: Arc<F>,
                            on_log: Arc<L>| {
            thread::spawn(move || {
                let mut q = iface.bulk_in_queue(ep);
                let mut errors = 0;
                for _ in 0..queue_depth {
                    q.submit(RequestBuffer::new(buf_sz));
                }
                while let Some(comp) = block_on(or(
                    async {
                        let _ = stopped.recv().await;
                        None
                    },
                    async { Some(q.next_complete().await) },
                )) {
                    match comp.status {
                        Ok(()) => {
                            errors = 0;
                            // A decoder panic must not kill the reader and silently end the stream.
                            if !comp.data.is_empty()
                                && catch_unwind(AssertUnwindSafe(|| on_data(ch, &comp.data)))
                                    .is_err()
                            {
                                on_log(format!("USB {ch:?} packet handler panicked; data dropped"));
                            }
                            q.submit(RequestBuffer::reuse(comp.data, buf_sz));
                        }
                        Err(e) => {
                            on_log(format!("USB {ch:?} IN (0x{ep:02x}) error: {e}"));
                            errors += 1;
                            if e == nusb::transfer::TransferError::Disconnected
                                || errors >= MAX_CONSECUTIVE_ERRORS
                            {
                                on_log(format!("USB {ch:?} reader stopped"));
                                break;
                            }
                            q.submit(RequestBuffer::reuse(comp.data, buf_sz));
                        }
                    }
                }
                q.cancel_all();
            })
        };

        threads.push(spawn_reader(
            ctrl_iface.clone(),
            Channel::Control,
            eps.ctrl_ep_in,
            65536,
            2,
            stopped.clone(),
            on_data.clone(),
            on_log.clone(),
        ));
        threads.push(spawn_reader(
            event_iface.clone(),
            Channel::Event,
            eps.event_ep_in,
            65536,
            2,
            stopped.clone(),
            on_data.clone(),
            on_log.clone(),
        ));
        threads.push(spawn_reader(
            stream_iface.clone(),
            Channel::Stream,
            eps.stream_ep_in,
            1024 * 1024, // 1 MiB USB 3.0 bulk buffers!
            4,
            stopped,
            on_data,
            on_log,
        ));

        Ok(Self {
            ctrl_iface,
            event_iface,
            _stream_iface: stream_iface,
            endpoints: eps,
            description: desc,
            serial,
            stop,
            tx_lock: Mutex::new(()),
            threads,
        })
    }

    /// Send one bulk OUT transfer. Fails after two seconds instead of blocking forever.
    pub fn send(&self, ch: Channel, data: &[u8]) -> Result<()> {
        let _g = crate::lock(&self.tx_lock);
        let (iface, ep) = match ch {
            Channel::Control => (&self.ctrl_iface, self.endpoints.ctrl_ep_out),
            Channel::Event => (&self.event_iface, self.endpoints.event_ep_out),
            Channel::Stream => bail!("Stream channel is IN-only"),
        };
        let comp = block_on_timeout(iface.bulk_out(ep, data.to_vec()), OUT_TIMEOUT)
            .with_context(|| format!("USB bulk OUT 0x{ep:02x} timed out"))?;
        comp.status
            .with_context(|| format!("USB bulk OUT 0x{ep:02x} failed"))?;
        Ok(())
    }

    /// Stop and join the reader threads. Called automatically on drop.
    pub fn close(&mut self) {
        self.stop.close();
        for reader in self.threads.drain(..) {
            let _ = reader.join();
        }
    }
}

impl Drop for UsbTransport {
    fn drop(&mut self) {
        self.close();
    }
}

struct ThreadWaker(Thread);

impl Wake for ThreadWaker {
    fn wake(self: Arc<Self>) {
        self.0.unpark();
    }
}

/// Poll `future` on this thread until it completes or `timeout` passes. Dropping a pending
/// nusb transfer cancels it.
fn block_on_timeout<F: Future>(future: F, timeout: Duration) -> Option<F::Output> {
    let waker = Waker::from(Arc::new(ThreadWaker(thread::current())));
    let mut cx = TaskContext::from_waker(&waker);
    let mut future = std::pin::pin!(future);
    let deadline = Instant::now() + timeout;
    loop {
        if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
            return Some(output);
        }
        let remaining = deadline.saturating_duration_since(Instant::now());
        if remaining.is_zero() {
            return None;
        }
        thread::park_timeout(remaining);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_on_timeout_returns_ready_and_gives_up_on_pending() {
        assert_eq!(block_on_timeout(async { 7 }, Duration::ZERO), Some(7));
        let start = Instant::now();
        assert_eq!(
            block_on_timeout(std::future::pending::<()>(), Duration::from_millis(20)),
            None
        );
        assert!(start.elapsed() >= Duration::from_millis(20));
    }
}

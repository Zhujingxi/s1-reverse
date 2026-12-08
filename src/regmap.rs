//! GenICam-style `camera2.xml` register map parser for Bambu Lab S1.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegValueType {
    Integer,
    Short,
    Long,
    Float,
    String,
    Enumeration,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RegEnumItem {
    pub name: String,
    pub value: i64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RegisterEntry {
    pub category: String,
    pub name: String,
    pub display_name: String,
    pub tooltip: String,
    pub group: String,
    pub value_type: RegValueType,
    pub reg_addr: u64,
    pub reg_len: u32,
    pub read_only: bool,
    pub is_hex: bool,
    pub min_val: f64,
    pub max_val: f64,
    pub has_range: bool,
    pub enum_items: Vec<RegEnumItem>,
}

fn extract_attr(tag: &str, attr: &str) -> Option<String> {
    let key = format!("{attr}=");
    let pos = tag.find(&key)? + key.len();
    let rest = &tag[pos..];
    let q = rest.chars().next()?;
    if q != '"' && q != '\'' {
        return None;
    }
    let inner = &rest[1..];
    let end = inner.find(q)?;
    Some(inner[..end].to_string())
}

fn extract_child_text(body: &str, tag: &str) -> Option<String> {
    let open = format!("<{tag}");
    let p = body.find(&open)?;
    let gt = body[p..].find('>')? + p;
    let close = format!("</{tag}>");
    let end = body[gt + 1..].find(&close)? + gt + 1;
    Some(body[gt + 1..end].trim().to_string())
}

fn parse_u64_auto(s: &str) -> u64 {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).unwrap_or(0)
    } else {
        s.parse::<u64>().unwrap_or(0)
    }
}

fn parse_i64_auto(s: &str) -> i64 {
    let s = s.trim();
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        i64::from_str_radix(hex, 16).unwrap_or(0)
    } else {
        s.parse::<i64>().unwrap_or(0)
    }
}

pub fn parse_camera_xml(xml: &str) -> Vec<RegisterEntry> {
    let mut entries = Vec::new();
    let mut current_category = "General".to_string();

    const NODE_TYPES: [(&str, RegValueType); 6] = [
        ("Integer", RegValueType::Integer),
        ("Short", RegValueType::Short),
        ("Long", RegValueType::Long),
        ("Float", RegValueType::Float),
        ("String", RegValueType::String),
        ("Enumeration", RegValueType::Enumeration),
    ];

    let bytes = xml.as_bytes();
    let mut pos = 0;
    while pos < bytes.len() {
        let Some(lt_rel) = xml[pos..].find('<') else {
            break;
        };
        let lt = pos + lt_rel;
        let Some(gt_rel) = xml[lt + 1..].find('>') else {
            break;
        };
        let gt = lt + 1 + gt_rel;
        let tag = &xml[lt + 1..gt];
        pos = gt + 1;

        if tag.is_empty() || tag.starts_with('!') || tag.starts_with('?') || tag.starts_with('/') {
            continue;
        }

        let tname = tag
            .split(|c: char| c.is_whitespace() || c == '/')
            .next()
            .unwrap_or("");

        if tname == "Category" {
            if let Some(cname) = extract_attr(tag, "name").or_else(|| extract_attr(tag, "Name")) {
                current_category = cname;
            }
            continue;
        }

        for &(nt, vtype) in &NODE_TYPES {
            if tname != nt {
                continue;
            }
            let close_tag = format!("</{nt}>");
            let Some(close_rel) = xml[pos..].find(&close_tag) else {
                break;
            };
            let body = &xml[pos..pos + close_rel];
            pos += close_rel + close_tag.len();

            let name = extract_attr(tag, "name")
                .or_else(|| extract_attr(tag, "Name"))
                .unwrap_or_default();
            let addr_s = extract_child_text(body, "RegAddr").unwrap_or_default();
            if name.is_empty() || addr_s.is_empty() {
                break;
            }
            let len_s = extract_child_text(body, "RegLen").unwrap_or_default();
            let reg_len = if len_s.is_empty() {
                4
            } else {
                parse_u64_auto(&len_s).max(1) as u32
            };
            let ro_s = extract_child_text(body, "IsReadOnly").unwrap_or_default();
            let read_only = matches!(ro_s.as_str(), "1" | "true" | "True");
            let is_hex = extract_child_text(body, "Base").as_deref() == Some("16");
            let display_name =
                extract_child_text(body, "DisplayName").unwrap_or_else(|| name.clone());
            let tooltip = extract_child_text(body, "Tooltips").unwrap_or_default();
            let group = extract_child_text(body, "Group").unwrap_or_default();

            let min_s = extract_child_text(body, "MinValue");
            let max_s = extract_child_text(body, "MaxValue");
            let (has_range, min_val, max_val) = match (min_s, max_s) {
                (Some(mn), Some(mx)) if !mn.is_empty() && !mx.is_empty() => (
                    true,
                    mn.parse::<f64>().unwrap_or(0.0),
                    mx.parse::<f64>().unwrap_or(100000.0),
                ),
                _ => (false, 0.0, 100000.0),
            };

            let mut enum_items = Vec::new();
            let mut ep = 0;
            while let Some(rel) = body[ep..].find("<EnumItem ") {
                let start = ep + rel;
                let Some(egt_rel) = body[start..].find('>') else {
                    break;
                };
                let egt = start + egt_rel;
                let etag = &body[start + 1..egt];
                let mut ename = extract_attr(etag, "name")
                    .or_else(|| extract_attr(etag, "Name"))
                    .unwrap_or_default();
                let mut evalue = extract_attr(etag, "value")
                    .or_else(|| extract_attr(etag, "Value"))
                    .map(|s| parse_i64_auto(&s));

                if evalue.is_some() || etag.ends_with('/') {
                    ep = egt + 1;
                } else if let Some(end_rel) = body[egt + 1..].find("</EnumItem>") {
                    let ebody = &body[egt + 1..egt + 1 + end_rel];
                    if ename.is_empty() {
                        ename = extract_child_text(ebody, "Name")
                            .or_else(|| extract_child_text(ebody, "name"))
                            .unwrap_or_default();
                    }
                    let vtxt = extract_child_text(ebody, "Value")
                        .or_else(|| extract_child_text(ebody, "value"))
                        .unwrap_or_else(|| ebody.trim().to_string());
                    evalue = Some(parse_i64_auto(&vtxt));
                    ep = egt + 1 + end_rel + "</EnumItem>".len();
                } else {
                    ep = egt + 1;
                }

                if !ename.is_empty() {
                    enum_items.push(RegEnumItem {
                        name: ename,
                        value: evalue.unwrap_or(0),
                    });
                }
            }

            entries.push(RegisterEntry {
                category: current_category.clone(),
                name,
                display_name,
                tooltip,
                group,
                value_type: vtype,
                reg_addr: parse_u64_auto(&addr_s),
                reg_len,
                read_only,
                is_hex,
                min_val,
                max_val,
                has_range,
                enum_items,
            });
            break;
        }
    }

    entries
}

#[cfg(test)]
mod tests {
    use super::parse_camera_xml;

    #[test]
    fn enum_parses_first_item_inside_container() {
        let xml = r#"<Enumeration Name="ImageMode"><RegAddr>0x5000</RegAddr>
            <EnumItems>
                <EnumItem Name="RawImage"><Value>0</Value></EnumItem>
                <EnumItem Name="Jpeg" Value="6" />
            </EnumItems>
            </Enumeration>"#;
        let entries = parse_camera_xml(xml);
        let items = &entries[0].enum_items;
        assert_eq!(items.len(), 2);
        assert_eq!((items[0].name.as_str(), items[0].value), ("RawImage", 0));
        assert_eq!((items[1].name.as_str(), items[1].value), ("Jpeg", 6));
    }
}

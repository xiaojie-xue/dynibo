//! URDF loop extensions, resolved only after the tree's BFS ordering is known.
use super::Link;
use crate::{Error, Result};
use nalgebra::Vector3;
use xml::{Element, Xml};

/// Geometric constraints between two link-local points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConstraintKind {
    /// Point coincidence, three scalar rows in root axes.
    Spherical,
    /// Half the squared distance error, one row. The parameter is the length in metres.
    Distance(f64),
}
impl ConstraintKind {
    /// Number of scalar equations.
    pub const fn dimension(self) -> usize {
        match self {
            Self::Spherical => 3,
            Self::Distance(_) => 1,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Anchor {
    pub link: usize,
    pub offset: Vector3<f64>,
}

#[derive(Clone, Debug)]
pub(crate) struct Constraint {
    pub name: String,
    pub kind: ConstraintKind,
    pub a: Anchor,
    pub b: Anchor,
}

fn attr<'a>(e: &'a Element, key: &str) -> Result<&'a str> {
    e.get_attribute(key, None)
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| Error::InvalidModel(format!("{} requires {key}", e.name)))
}

fn number(s: &str) -> Result<f64> {
    s.parse::<f64>()
        .ok()
        .filter(|x| x.is_finite())
        .ok_or_else(|| Error::InvalidModel(format!("invalid constraint value {s}")))
}

fn check(e: &Element, attrs: &[&str], children: &[&str]) -> Result<()> {
    if e.attributes
        .keys()
        .any(|(k, ns)| ns.is_some() || !attrs.contains(&k.as_str()))
        || e.children.iter().any(|child| match child {
            Xml::ElementNode(c) => c.ns.is_some() || !children.contains(&c.name.as_str()),
            Xml::CharacterNode(s) | Xml::CDATANode(s) => !s.trim().is_empty(),
            _ => false,
        })
    {
        return Err(Error::InvalidModel(format!(
            "unexpected constraint content in {}",
            e.name
        )));
    }
    Ok(())
}

fn one<'a>(e: &'a Element, key: &str) -> Result<&'a Element> {
    let mut nodes = e.get_children(key, None);
    let first = nodes.next();
    first
        .filter(|_| nodes.next().is_none())
        .ok_or_else(|| Error::InvalidModel(format!("constraint requires exactly one {key}")))
}

fn anchor(e: &Element, links: &[Link]) -> Result<Anchor> {
    check(e, &["link", "xyz"], &[])?;
    let name = attr(e, "link")?;
    let link = links
        .iter()
        .position(|l| l.name() == name)
        .ok_or_else(|| Error::InvalidModel(format!("unknown constraint link {name}")))?;
    let mut offset = Vector3::zeros();
    if let Some(xyz) = e.get_attribute("xyz", None) {
        let mut parts = xyz.split_whitespace();
        if parts.clone().count() != 3 {
            return Err(Error::InvalidModel(
                "constraint xyz needs three components".into(),
            ));
        }
        for x in offset.iter_mut() {
            *x = number(parts.next().unwrap())?;
        }
    }
    Ok(Anchor { link, offset })
}

pub(super) fn parse(xml: &str, links: &[Link]) -> Result<Vec<Constraint>> {
    // urdf-rs drops custom top-level tags. Ordinary trees require no second parse.
    if !xml.contains("constraint") {
        return Ok(Vec::new());
    }
    let root = xml
        .parse::<Element>()
        .map_err(|e| Error::InvalidModel(e.to_string()))?;
    let mut result = Vec::<Constraint>::new();
    for e in root.get_children("constraint", None) {
        let name = attr(e, "name")?;
        if result.iter().any(|c| c.name == name) {
            return Err(Error::InvalidModel(format!("duplicate constraint {name}")));
        }
        let kind = match attr(e, "type")? {
            "spherical" => {
                check(e, &["name", "type"], &["frame_a", "frame_b"])?;
                ConstraintKind::Spherical
            }
            "distance" => {
                check(e, &["name", "type"], &["frame_a", "frame_b", "distance"])?;
                let d = one(e, "distance")?;
                check(d, &["value"], &[])?;
                let l = number(attr(d, "value")?)?;
                if l <= 0.0 || !(l * l).is_normal() {
                    return Err(Error::InvalidModel(format!("invalid distance in {name}")));
                }
                ConstraintKind::Distance(l)
            }
            other => {
                return Err(Error::InvalidModel(format!(
                    "unsupported constraint type {other}"
                )));
            }
        };
        let a = anchor(one(e, "frame_a")?, links)?;
        let b = anchor(one(e, "frame_b")?, links)?;
        if a.link == b.link {
            return Err(Error::InvalidModel(format!(
                "constraint {name} needs distinct links"
            )));
        }
        result.push(Constraint {
            name: name.to_owned(),
            kind,
            a,
            b,
        });
    }
    Ok(result)
}

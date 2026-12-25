use std::fmt;

/// A single node in a KiCad S-expression tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SExpr {
    /// Unquoted or quoted atomic token.
    Atom(String),
    /// Parenthesized list of child S-expression nodes.
    List(Vec<SExpr>),
}

/// Error returned when parsing a KiCad S-expression fails.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SExprError {
    /// 1-based line number where the syntax error occurred.
    pub line: usize,
    /// Human-readable description of the parse error.
    pub message: String,
}

impl fmt::Display for SExprError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "s-expr parse error at line {}: {}",
            self.line, self.message
        )
    }
}

impl std::error::Error for SExprError {}

impl SExpr {
    /// Return the underlying string if this node is an [`SExpr::Atom`].
    #[inline]
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Self::Atom(s) => Some(s.as_str()),
            Self::List(_) => None,
        }
    }

    /// Return the child slice if this node is an [`SExpr::List`].
    #[inline]
    pub fn as_list(&self) -> Option<&[SExpr]> {
        match self {
            Self::List(items) => Some(items.as_slice()),
            Self::Atom(_) => None,
        }
    }

    /// Parse this atom as an `f64`, returning `None` for lists or non-numeric atoms.
    #[inline]
    pub fn as_f64(&self) -> Option<f64> {
        self.as_atom()?.parse::<f64>().ok()
    }

    /// Parse this atom as a `u32`, returning `None` for lists or non-integer atoms.
    #[inline]
    pub fn as_u32(&self) -> Option<u32> {
        self.as_atom()?.parse::<u32>().ok()
    }

    /// Return the leading atom tag of a list node, e.g. `"footprint"` for `(footprint ...)`.
    #[inline]
    pub fn tag(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    /// Find the first child list whose tag matches `name`.
    pub fn find_child(&self, name: &str) -> Option<&[SExpr]> {
        let items = self.as_list()?;
        for item in items.iter().skip(1) {
            if item.tag() == Some(name) {
                return item.as_list();
            }
        }
        None
    }

    /// Iterate over all child lists whose tag matches `name`.
    pub fn children_with_tag<'a>(
        &'a self,
        name: &'a str,
    ) -> impl Iterator<Item = &'a [SExpr]> + 'a {
        let slice = self.as_list().unwrap_or(&[]);
        slice
            .iter()
            .skip(1)
            .filter_map(move |item| (item.tag() == Some(name)).then(|| item.as_list()).flatten())
    }
}

/// Find the first child list in a slice (skipping element 0, the tag) matching `name`.
pub fn find_child_in<'a>(items: &'a [SExpr], name: &str) -> Option<&'a [SExpr]> {
    for item in items.iter().skip(1) {
        if item.tag() == Some(name) {
            return item.as_list();
        }
    }
    None
}

/// Iterate over all child lists in a slice (skipping element 0, the tag) matching `name`.
pub fn children_in<'a>(
    items: &'a [SExpr],
    name: &'a str,
) -> impl Iterator<Item = &'a [SExpr]> + 'a {
    items
        .iter()
        .skip(1)
        .filter_map(move |item| (item.tag() == Some(name)).then(|| item.as_list()).flatten())
}

/// Parse a complete S-expression document (non-recursive stack parser).
///
/// # Examples
///
/// ```
/// use pcb_io::parse_sexpr;
///
/// let tree = parse_sexpr(r#"(kicad_pcb (version 20240108) (net 1 "GND"))"#).unwrap();
/// assert_eq!(tree.tag(), Some("kicad_pcb"));
/// assert_eq!(tree.find_child("version").unwrap()[1].as_u32(), Some(20240108));
/// ```
pub fn parse_sexpr(input: &str) -> Result<SExpr, SExprError> {
    let bytes = input.as_bytes();
    let len = bytes.len();
    let mut i = 0usize;
    let mut line = 1usize;

    let mut stack: Vec<Vec<SExpr>> = Vec::new();
    let mut root: Option<SExpr> = None;

    while i < len {
        let b = bytes[i];
        match b {
            b' ' | b'\t' | b'\r' => {
                i += 1;
            }
            b'\n' => {
                line += 1;
                i += 1;
            }
            b'#' => {
                // Skip line comments if present.
                while i < len && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            b'(' => {
                stack.push(Vec::new());
                i += 1;
            }
            b')' => {
                let completed = stack.pop().ok_or_else(|| SExprError {
                    line,
                    message: "unexpected closing ')'".into(),
                })?;
                let node = SExpr::List(completed);
                if let Some(parent) = stack.last_mut() {
                    parent.push(node);
                } else if root.is_none() {
                    root = Some(node);
                } else {
                    return Err(SExprError {
                        line,
                        message: "unexpected trailing top-level expression".into(),
                    });
                }
                i += 1;
            }
            b'"' => {
                let start_line = line;
                i += 1;
                let mut s = String::new();
                let mut closed = false;
                while i < len {
                    let ch = bytes[i];
                    if ch == b'\\' {
                        let mut chars = input[i..].chars();
                        let _backslash = chars.next();
                        let Some(raw) = chars.next() else {
                            return Err(SExprError {
                                line: start_line,
                                message: "unterminated escape in quoted string".into(),
                            });
                        };
                        let escaped = match raw {
                            'n' => '\n',
                            'r' => '\r',
                            't' => '\t',
                            // `\"`, `\\`, and any unknown escape pass through literally.
                            other => other,
                        };
                        s.push(escaped);
                        i = len.saturating_sub(chars.as_str().len());
                    } else if ch == b'"' {
                        i += 1;
                        closed = true;
                        break;
                    } else {
                        if ch == b'\n' {
                            line += 1;
                        }
                        // Preserve valid UTF-8 characters.
                        let ch_str = &input[i..];
                        let c = ch_str.chars().next().unwrap();
                        s.push(c);
                        i += c.len_utf8();
                    }
                }
                if !closed {
                    return Err(SExprError {
                        line: start_line,
                        message: "unterminated quoted string".into(),
                    });
                }
                let node = SExpr::Atom(s);
                if let Some(parent) = stack.last_mut() {
                    parent.push(node);
                } else if root.is_none() {
                    root = Some(node);
                } else {
                    return Err(SExprError {
                        line,
                        message: "unexpected top-level string".into(),
                    });
                }
            }
            _ => {
                let start = i;
                while i < len {
                    match bytes[i] {
                        b' ' | b'\t' | b'\r' | b'\n' | b'(' | b')' | b'"' => break,
                        _ => i += 1,
                    }
                }
                if i == start {
                    return Err(SExprError {
                        line,
                        message: "unexpected delimiter while scanning atom".into(),
                    });
                }
                let atom = input[start..i].to_string();
                let node = SExpr::Atom(atom);
                if let Some(parent) = stack.last_mut() {
                    parent.push(node);
                } else if root.is_none() {
                    root = Some(node);
                } else {
                    return Err(SExprError {
                        line,
                        message: "unexpected top-level atom".into(),
                    });
                }
            }
        }
    }

    if !stack.is_empty() {
        return Err(SExprError {
            line,
            message: format!("{} unclosed '(' at end of file", stack.len()),
        });
    }

    root.ok_or_else(|| SExprError {
        line: 1,
        message: "empty S-expression input".into(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_nested_kicad_sexpr_with_escapes() {
        let doc = r#"(kicad_pcb (version 20240108) (generator "pcbnew \"test\"") (net 1 "GND"))"#;
        let tree = parse_sexpr(doc).unwrap();
        assert_eq!(tree.tag(), Some("kicad_pcb"));
        let ver = tree.find_child("version").unwrap();
        assert_eq!(ver[1].as_u32(), Some(20240108));
        let generator_node = tree.find_child("generator").unwrap();
        assert_eq!(generator_node[1].as_atom(), Some("pcbnew \"test\""));
    }

    #[test]
    fn rejects_unclosed_parens() {
        assert!(parse_sexpr("(kicad_pcb (version 1)").is_err());
        let err = parse_sexpr("(kicad_pcb))").unwrap_err();
        let rendered = format!("{err}");
        assert!(rendered.contains("s-expr parse error"));
    }

    #[test]
    fn handles_comments_newlines_and_escapes() {
        let doc = "# leading comment\n(kicad_pcb\n  # inline comment\n  (title \"a\\nb\\rc\\td\\\\e\")\n  (num 42)\n)";
        let tree = parse_sexpr(doc).unwrap();
        assert_eq!(tree.tag(), Some("kicad_pcb"));
        let title = tree.find_child("title").unwrap();
        assert_eq!(title[1].as_atom(), Some("a\nb\rc\td\\e"));
        let num = tree.find_child("num").unwrap();
        assert_eq!(num[1].as_u32(), Some(42));
    }

    #[test]
    fn handles_escaped_multibyte_utf8_and_unknown_escapes() {
        let tree = parse_sexpr("(a \"\\é\" \"pre\\🦀post\" \"\\x\")").unwrap();
        let list = tree.as_list().unwrap();
        assert_eq!(list[1].as_atom(), Some("é"));
        assert_eq!(list[2].as_atom(), Some("pre🦀post"));
        assert_eq!(list[3].as_atom(), Some("x"));
    }

    #[test]
    fn rejects_unterminated_escape_in_quoted_string() {
        let err = parse_sexpr("(a \"abc\\").unwrap_err();
        assert!(err.message.contains("unterminated escape"));
    }
}

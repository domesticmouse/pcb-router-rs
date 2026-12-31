use std::borrow::Cow;

use winnow::Parser;
use winnow::error::ContextError;
use winnow::token::{any, take_till, take_while};

/// A single node in a KiCad S-expression tree.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SExpr<'a> {
    /// Unquoted or quoted atomic token.
    ///
    /// Unescaped atoms and unescaped quoted strings borrow directly from the
    /// input slice (`Cow::Borrowed`); quoted strings with escape sequences
    /// decode into an owned `String` (`Cow::Owned`).
    Atom(Cow<'a, str>),
    /// Parenthesized list of child S-expression nodes.
    List(Vec<SExpr<'a>>),
}

impl Drop for SExpr<'_> {
    fn drop(&mut self) {
        let Self::List(children) = self else {
            return;
        };
        if children.is_empty() {
            return;
        }
        let mut stack = std::mem::take(children);
        while let Some(mut node) = stack.pop() {
            if let Self::List(ref mut inner) = node {
                stack.append(inner);
            }
        }
    }
}

/// Error returned when parsing a KiCad S-expression fails.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
#[error("s-expr parse error at line {line}: {message}")]
pub struct SExprError {
    /// 1-based line number where the syntax error occurred.
    pub line: usize,
    /// Human-readable description of the parse error.
    pub message: String,
}

impl<'a> SExpr<'a> {
    /// Return the underlying string if this node is an [`SExpr::Atom`].
    #[inline]
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Self::Atom(s) => Some(s.as_ref()),
            Self::List(_) => None,
        }
    }

    /// Return the child slice if this node is an [`SExpr::List`].
    #[inline]
    pub fn as_list(&self) -> Option<&[SExpr<'a>]> {
        match self {
            Self::List(items) => Some(items.as_slice()),
            Self::Atom(_) => None,
        }
    }

    /// Parse this atom as a finite `f64`, returning `None` for lists, non-numeric atoms,
    /// `NaN`, or infinities.
    #[inline]
    pub fn as_f64(&self) -> Option<f64> {
        self.as_atom()?
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
    }

    /// Parse this atom as a `u32`, returning `None` for lists or non-integer atoms.
    #[inline]
    pub fn as_u32(&self) -> Option<u32> {
        self.as_atom()?.parse::<u32>().ok()
    }

    /// Parse this atom as an `i64`, returning `None` for lists or non-integer atoms.
    #[inline]
    pub fn as_i64(&self) -> Option<i64> {
        self.as_atom()?.parse::<i64>().ok()
    }

    /// Return the leading atom tag of a list node, e.g. `"footprint"` for `(footprint ...)`.
    #[inline]
    pub fn tag(&self) -> Option<&str> {
        self.as_list()?.first()?.as_atom()
    }

    /// Find the first child list whose tag matches `name`.
    pub fn find_child(&self, name: &str) -> Option<&[SExpr<'a>]> {
        let items = self.as_list()?;
        for item in items.iter().skip(1) {
            if item.tag() == Some(name) {
                return item.as_list();
            }
        }
        None
    }

    /// Iterate over all child lists whose tag matches `name`.
    pub fn children_with_tag<'b>(
        &'b self,
        name: &'b str,
    ) -> impl Iterator<Item = &'b [SExpr<'a>]> + 'b {
        let slice = self.as_list().unwrap_or(&[]);
        slice
            .iter()
            .skip(1)
            .filter_map(move |item| (item.tag() == Some(name)).then(|| item.as_list()).flatten())
    }
}

/// Find the first child list in a slice (skipping element 0, the tag) matching `name`.
pub fn find_child_in<'a, 'b>(items: &'b [SExpr<'a>], name: &str) -> Option<&'b [SExpr<'a>]> {
    for item in items.iter().skip(1) {
        if item.tag() == Some(name) {
            return item.as_list();
        }
    }
    None
}

/// Iterate over all child lists in a slice (skipping element 0, the tag) matching `name`.
pub fn children_in<'a, 'b>(
    items: &'b [SExpr<'a>],
    name: &'b str,
) -> impl Iterator<Item = &'b [SExpr<'a>]> + 'b {
    items
        .iter()
        .skip(1)
        .filter_map(move |item| (item.tag() == Some(name)).then(|| item.as_list()).flatten())
}

/// Compute the 1-based line number of `rest` within `full`.
pub(crate) fn line_number(full: &str, rest: &str) -> usize {
    let offset = full.len().saturating_sub(rest.len());
    1 + full.as_bytes()[..offset]
        .iter()
        .filter(|&&b| b == b'\n')
        .count()
}

/// Advance past ASCII whitespace and `#` line comments, returning the remaining slice.
pub(crate) fn skip_ws_and_comments(mut input: &str) -> &str {
    loop {
        let _: Result<&str, ContextError> =
            take_while(0.., |c: char| matches!(c, ' ' | '\t' | '\r' | '\n')).parse_next(&mut input);
        if input.starts_with('#') {
            let _: Result<&str, ContextError> = take_till(0.., '\n').parse_next(&mut input);
        } else {
            return input;
        }
    }
}

/// Parse a double-quoted string starting at the opening `'"'`.
///
/// Returns `(decoded, rest)` where `decoded` is `Cow::Borrowed` when the string
/// contains no escape sequences and `Cow::Owned` when escape sequences must be
/// decoded.
fn parse_quoted_string<'a>(
    full: &str,
    mut input: &'a str,
) -> Result<(Cow<'a, str>, &'a str), SExprError> {
    let start = input;
    let _ = any::<&str, ContextError>.parse_next(&mut input);
    let first = take_till::<_, _, ContextError>(0.., |c: char| matches!(c, '"' | '\\'))
        .parse_next(&mut input)
        .unwrap_or("");

    match any::<&str, ContextError>.parse_next(&mut input) {
        Ok('"') => Ok((Cow::Borrowed(first), input)),
        Ok('\\') => {
            let mut owned = String::from(first);
            loop {
                let Ok(raw) = any::<&str, ContextError>.parse_next(&mut input) else {
                    return Err(SExprError {
                        line: line_number(full, start),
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
                owned.push(escaped);

                let chunk = take_till::<_, _, ContextError>(0.., |c: char| matches!(c, '"' | '\\'))
                    .parse_next(&mut input)
                    .unwrap_or("");
                owned.push_str(chunk);

                match any::<&str, ContextError>.parse_next(&mut input) {
                    Ok('"') => return Ok((Cow::Owned(owned), input)),
                    Ok('\\') => continue,
                    _ => {
                        return Err(SExprError {
                            line: line_number(full, start),
                            message: "unterminated quoted string".into(),
                        });
                    }
                }
            }
        }
        _ => Err(SExprError {
            line: line_number(full, start),
            message: "unterminated quoted string".into(),
        }),
    }
}

fn is_atom_delimiter(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\r' | '\n' | '(' | ')' | '"')
}

fn push_node<'a>(
    node: SExpr<'a>,
    stack: &mut [Vec<SExpr<'a>>],
    root: &mut Option<SExpr<'a>>,
    full: &str,
    token_start: &str,
) -> Result<(), SExprError> {
    if let Some(parent) = stack.last_mut() {
        parent.push(node);
        Ok(())
    } else if root.is_none() {
        *root = Some(node);
        Ok(())
    } else {
        Err(SExprError {
            line: line_number(full, token_start),
            message: "unexpected trailing top-level expression".into(),
        })
    }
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
pub fn parse_sexpr(input: &str) -> Result<SExpr<'_>, SExprError> {
    let mut rest = input;
    let mut stack: Vec<Vec<SExpr<'_>>> = Vec::new();
    let mut root: Option<SExpr<'_>> = None;

    loop {
        rest = skip_ws_and_comments(rest);
        let token_start = rest;
        let Some(ch) = rest.as_bytes().first().copied() else {
            break;
        };

        match ch {
            b'(' => {
                if stack.is_empty() && root.is_some() {
                    return Err(SExprError {
                        line: line_number(input, token_start),
                        message: "unexpected trailing top-level expression".into(),
                    });
                }
                let _ = any::<&str, ContextError>.parse_next(&mut rest);
                stack.push(Vec::new());
            }
            b')' => {
                let _ = any::<&str, ContextError>.parse_next(&mut rest);
                let completed = stack.pop().ok_or_else(|| SExprError {
                    line: line_number(input, token_start),
                    message: "unexpected closing ')'".into(),
                })?;
                push_node(
                    SExpr::List(completed),
                    &mut stack,
                    &mut root,
                    input,
                    token_start,
                )?;
            }
            b'"' => {
                let (s, next) = parse_quoted_string(input, rest)?;
                rest = next;
                push_node(SExpr::Atom(s), &mut stack, &mut root, input, token_start)?;
            }
            _ => {
                let Ok(atom) =
                    take_till::<_, _, ContextError>(1.., is_atom_delimiter).parse_next(&mut rest)
                else {
                    return Err(SExprError {
                        line: line_number(input, token_start),
                        message: "unexpected delimiter while scanning atom".into(),
                    });
                };
                push_node(
                    SExpr::Atom(Cow::Borrowed(atom)),
                    &mut stack,
                    &mut root,
                    input,
                    token_start,
                )?;
            }
        }
    }

    if !stack.is_empty() {
        return Err(SExprError {
            line: line_number(input, rest),
            message: format!("{} unclosed '(' at end of file", stack.len()),
        });
    }

    root.ok_or_else(|| SExprError {
        line: 1,
        message: "empty S-expression input".into(),
    })
}

/// Skip a double-quoted string starting at the opening `'"'` without allocating,
/// returning the remaining slice after the closing quote.
fn skip_quoted_string<'a>(full: &str, mut input: &'a str) -> Result<&'a str, SExprError> {
    let start = input;
    let _ = any::<&str, ContextError>.parse_next(&mut input);
    loop {
        let _ = take_till::<_, _, ContextError>(0.., |c: char| matches!(c, '"' | '\\'))
            .parse_next(&mut input);
        match any::<&str, ContextError>.parse_next(&mut input) {
            Ok('"') => return Ok(input),
            Ok('\\') => {
                if any::<&str, ContextError>.parse_next(&mut input).is_err() {
                    return Err(SExprError {
                        line: line_number(full, start),
                        message: "unterminated escape in quoted string".into(),
                    });
                }
            }
            _ => {
                return Err(SExprError {
                    line: line_number(full, start),
                    message: "unterminated quoted string".into(),
                });
            }
        }
    }
}

/// Skip a single S-expression (atom, quoted string, or balanced parenthesized list)
/// without allocating an AST, returning the raw slice of the skipped expression.
///
/// Leading ASCII whitespace and `#` line comments are skipped before the expression;
/// on success, `input` is advanced immediately past the skipped expression. On error,
/// `input` is left unchanged.
///
/// # Examples
///
/// ```
/// use pcb_io::skip_sexpr;
///
/// let mut rest = "(ignored (nested 1 2)) (keep 3)";
/// assert_eq!(skip_sexpr(&mut rest).unwrap(), "(ignored (nested 1 2))");
/// assert_eq!(skip_sexpr(&mut rest).unwrap(), "(keep 3)");
/// assert!(rest.is_empty());
/// ```
pub fn skip_sexpr<'a>(input: &mut &'a str) -> Result<&'a str, SExprError> {
    let full = *input;
    let mut rest = skip_ws_and_comments(full);
    let expr_start = rest;
    if rest.is_empty() {
        return Err(SExprError {
            line: 1,
            message: "empty S-expression input".into(),
        });
    }

    let mut depth = 0usize;
    loop {
        let Some(ch) = rest.as_bytes().first().copied() else {
            return Err(SExprError {
                line: line_number(full, rest),
                message: format!("{depth} unclosed '(' at end of file"),
            });
        };
        match ch {
            b'(' => {
                let _ = any::<&str, ContextError>.parse_next(&mut rest);
                depth += 1;
            }
            b')' => {
                if depth == 0 {
                    return Err(SExprError {
                        line: line_number(full, rest),
                        message: "unexpected closing ')'".into(),
                    });
                }
                let _ = any::<&str, ContextError>.parse_next(&mut rest);
                depth -= 1;
            }
            b'"' => {
                rest = skip_quoted_string(full, rest)?;
            }
            _ => {
                if take_till::<_, _, ContextError>(1.., is_atom_delimiter)
                    .parse_next(&mut rest)
                    .is_err()
                {
                    return Err(SExprError {
                        line: line_number(full, rest),
                        message: "unexpected delimiter while scanning atom".into(),
                    });
                }
            }
        }
        if depth == 0 {
            break;
        }
        rest = skip_ws_and_comments(rest);
    }

    let consumed = expr_start.len() - rest.len();
    *input = rest;
    Ok(&expr_start[..consumed])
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

    #[test]
    fn borrows_unescaped_atoms_and_strings_and_owns_escaped_strings() {
        let doc = r#"(kicad_pcb "GND" "escaped\nline")"#;
        let tree: SExpr<'_> = parse_sexpr(doc).unwrap();
        let list = tree.as_list().unwrap();

        assert!(matches!(&list[0], SExpr::Atom(Cow::Borrowed("kicad_pcb"))));
        assert!(matches!(&list[1], SExpr::Atom(Cow::Borrowed("GND"))));
        assert!(matches!(
            &list[2],
            SExpr::Atom(Cow::Owned(s)) if s == "escaped\nline"
        ));
    }

    #[test]
    fn deeply_nested_sexpr_does_not_overflow_stack() {
        let depth = 20_000;
        let mut doc = String::with_capacity(depth * 2 + 1);
        for _ in 0..depth {
            doc.push('(');
        }
        doc.push('a');
        for _ in 0..depth {
            doc.push(')');
        }

        let tree = parse_sexpr(&doc).unwrap();
        let mut cur = &tree;
        for _ in 0..depth {
            let list = cur.as_list().unwrap();
            assert_eq!(list.len(), 1);
            cur = &list[0];
        }
        assert_eq!(cur.as_atom(), Some("a"));
        drop(tree);
    }

    #[test]
    fn reports_accurate_line_numbers_and_rejects_invalid_inputs() {
        let empty = parse_sexpr("   # just a comment\n\t").unwrap_err();
        assert_eq!(empty.line, 1);
        assert!(empty.message.contains("empty"));

        let trailing = parse_sexpr("(a)\n\n(b)").unwrap_err();
        assert_eq!(trailing.line, 3);
        assert!(trailing.message.contains("trailing"));

        let trailing_atom = parse_sexpr("(a)\nfoo").unwrap_err();
        assert_eq!(trailing_atom.line, 2);

        let trailing_str = parse_sexpr("(a)\n\"foo\"").unwrap_err();
        assert_eq!(trailing_str.line, 2);

        let unclosed = parse_sexpr("(a\n  (b\n    c)").unwrap_err();
        assert_eq!(unclosed.line, 3);
        assert!(unclosed.message.contains("1 unclosed"));

        let unterminated_str = parse_sexpr("(a\n  \"hello\nworld").unwrap_err();
        assert_eq!(unterminated_str.line, 2);
        assert!(
            unterminated_str
                .message
                .contains("unterminated quoted string")
        );

        let unexpected_close = parse_sexpr("(a)\n)").unwrap_err();
        assert_eq!(unexpected_close.line, 2);
        assert!(unexpected_close.message.contains("unexpected closing ')'"));
    }

    #[test]
    fn skip_sexpr_skips_atoms_strings_and_nested_lists() {
        let mut rest = "  # comment\n  (fp \"(not) \\\"paren\\\"\" # ) comment\n    (at 1 2))  \"GND\" bare_atom";

        let first = skip_sexpr(&mut rest).unwrap();
        assert_eq!(
            first,
            "(fp \"(not) \\\"paren\\\"\" # ) comment\n    (at 1 2))"
        );
        let second = skip_sexpr(&mut rest).unwrap();
        assert_eq!(second, "\"GND\"");
        let third = skip_sexpr(&mut rest).unwrap();
        assert_eq!(third, "bare_atom");
        assert!(rest.is_empty());
    }

    #[test]
    fn skip_sexpr_handles_deep_nesting_and_reports_errors_without_consuming() {
        let depth = 20_000;
        let mut doc = String::with_capacity(depth * 2 + 6);
        for _ in 0..depth {
            doc.push('(');
        }
        doc.push('x');
        for _ in 0..depth {
            doc.push(')');
        }
        doc.push_str(" tail");

        let mut rest = doc.as_str();
        let skipped = skip_sexpr(&mut rest).unwrap();
        assert_eq!(skipped.len(), depth * 2 + 1);
        assert_eq!(rest, " tail");

        let mut empty = "  # only comment\n";
        let err = skip_sexpr(&mut empty).unwrap_err();
        assert_eq!(err.line, 1);
        assert!(err.message.contains("empty"));
        assert_eq!(empty, "  # only comment\n");

        let mut unexpected = "\n)";
        let err = skip_sexpr(&mut unexpected).unwrap_err();
        assert_eq!(err.line, 2);
        assert!(err.message.contains("unexpected closing ')'"));
        assert_eq!(unexpected, "\n)");

        let mut unclosed = "(a\n(b";
        let err = skip_sexpr(&mut unclosed).unwrap_err();
        assert_eq!(err.line, 2);
        assert!(err.message.contains("2 unclosed"));
        assert_eq!(unclosed, "(a\n(b");

        let mut bad_escape = "(a \"\\";
        let err = skip_sexpr(&mut bad_escape).unwrap_err();
        assert_eq!(err.line, 1);
        assert!(err.message.contains("unterminated escape"));
        assert_eq!(bad_escape, "(a \"\\");

        let mut bad_str = "\n\"unterminated";
        let err = skip_sexpr(&mut bad_str).unwrap_err();
        assert_eq!(err.line, 2);
        assert!(err.message.contains("unterminated quoted string"));
        assert_eq!(bad_str, "\n\"unterminated");
    }

    #[test]
    fn sexpr_error_display_and_source() {
        use std::error::Error as _;

        let err = SExprError {
            line: 42,
            message: "unexpected closing ')'".to_string(),
        };
        assert_eq!(
            err.to_string(),
            "s-expr parse error at line 42: unexpected closing ')'"
        );
        assert!(err.source().is_none());
    }

    #[test]
    fn as_f64_rejects_non_finite_values() {
        let tree =
            parse_sexpr("(vals NaN -NaN inf -inf infinity -infinity 0.0 -3.25 1e-9)").unwrap();
        let list = tree.as_list().unwrap();
        for item in &list[1..=6] {
            assert_eq!(
                item.as_f64(),
                None,
                "non-finite atom {:?} must return None",
                item.as_atom()
            );
        }
        assert_eq!(list[7].as_f64(), Some(0.0));
        assert_eq!(list[8].as_f64(), Some(-3.25));
        assert_eq!(list[9].as_f64(), Some(1e-9));
    }
}

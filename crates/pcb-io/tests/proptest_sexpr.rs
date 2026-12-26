//! Property-based tests for `pcb-io::sexpr` crash-freedom on arbitrary input
//! and balanced S-expression tree round-trip invariants.

use std::borrow::Cow;

use pcb_io::{SExpr, parse_sexpr, skip_sexpr};
use proptest::prelude::*;

/// Owned mirror of `SExpr<'_>` for generating arbitrary balanced trees and
/// verifying structural equality after format + parse round-trips.
#[derive(Clone, Debug, PartialEq, Eq)]
enum OwnedSExpr {
    BareAtom(String),
    QuotedAtom(String),
    List(Vec<OwnedSExpr>),
}

impl OwnedSExpr {
    fn format_into(&self, out: &mut String) {
        match self {
            Self::BareAtom(s) => out.push_str(s),
            Self::QuotedAtom(s) => {
                out.push('"');
                for ch in s.chars() {
                    match ch {
                        '"' => out.push_str("\\\""),
                        '\\' => out.push_str("\\\\"),
                        '\n' => out.push_str("\\n"),
                        '\r' => out.push_str("\\r"),
                        '\t' => out.push_str("\\t"),
                        other => out.push(other),
                    }
                }
                out.push('"');
            }
            Self::List(items) => {
                out.push('(');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(' ');
                    }
                    item.format_into(out);
                }
                out.push(')');
            }
        }
    }

    fn to_sexpr_string(&self) -> String {
        let mut out = String::new();
        self.format_into(&mut out);
        out
    }

    fn equals_parsed(&self, parsed: &SExpr<'_>) -> bool {
        match (self, parsed) {
            (Self::BareAtom(a) | Self::QuotedAtom(a), SExpr::Atom(b)) => a == b.as_ref(),
            (Self::List(a), SExpr::List(b)) => {
                a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.equals_parsed(y))
            }
            _ => false,
        }
    }
}

/// Safe bare-atom characters (not whitespace, parens, quotes, or leading `#`).
const BARE_FIRST_CHARS: &[char] = &[
    'a', 'b', 'z', 'A', 'Z', '0', '1', '9', '_', '-', '.', '/', '+', ':',
];
const BARE_REST_CHARS: &[char] = &[
    'a', 'b', 'z', 'A', 'Z', '0', '1', '9', '_', '-', '.', '/', '+', ':', '#',
];

/// Tricky alphabet for fuzzing parser error paths and edge cases.
const FUZZ_CHARS: &[char] = &[
    '(', ')', '"', '\\', '#', ' ', '\t', '\r', '\n', 'a', '0', '-', '.', 'é', '🦀',
];

/// Characters exercised inside quoted strings (including all escape-sensitive chars).
const QUOTED_CHARS: &[char] = &[
    'a', 'Z', '0', ' ', '\t', '\r', '\n', '"', '\\', '(', ')', '#', 'é', '🦀',
];

fn arb_bare_atom() -> impl Strategy<Value = String> {
    (
        proptest::sample::select(BARE_FIRST_CHARS),
        proptest::collection::vec(proptest::sample::select(BARE_REST_CHARS), 0..=12),
    )
        .prop_map(|(first, rest)| {
            let mut s = String::with_capacity(1 + rest.len());
            s.push(first);
            for ch in rest {
                s.push(ch);
            }
            s
        })
}

fn arb_quoted_string() -> impl Strategy<Value = String> {
    proptest::collection::vec(proptest::sample::select(QUOTED_CHARS), 0..=24)
        .prop_map(|chars| chars.into_iter().collect())
}

fn arb_fuzz_string() -> impl Strategy<Value = String> {
    prop_oneof![
        proptest::collection::vec(proptest::sample::select(FUZZ_CHARS), 0..=128)
            .prop_map(|chars| chars.into_iter().collect()),
        proptest::collection::vec(any::<char>(), 0..=128)
            .prop_map(|chars| chars.into_iter().collect()),
    ]
}

fn arb_owned_sexpr() -> impl Strategy<Value = OwnedSExpr> {
    let leaf = prop_oneof![
        arb_bare_atom().prop_map(OwnedSExpr::BareAtom),
        arb_quoted_string().prop_map(OwnedSExpr::QuotedAtom),
    ];
    leaf.prop_recursive(4, 48, 6, |inner| {
        proptest::collection::vec(inner, 0..=6).prop_map(OwnedSExpr::List)
    })
}

fn arb_ws_or_comment() -> impl Strategy<Value = String> {
    prop_oneof![
        Just(String::new()),
        Just(" ".to_string()),
        Just("\n\t  ".to_string()),
        Just(" # comment (with \"unclosed)\n ".to_string()),
    ]
}

proptest! {
    #[test]
    fn prop_parse_and_skip_sexpr_never_panic_on_arbitrary_strings(input in arb_fuzz_string()) {
        let parsed = parse_sexpr(&input);

        let mut rest = input.as_str();
        let skipped = skip_sexpr(&mut rest);

        match &skipped {
            Ok(slice) => {
                prop_assert!(slice.len() + rest.len() <= input.len());
                // Any slice accepted by `skip_sexpr` must itself parse cleanly.
                let reparsed = parse_sexpr(slice);
                prop_assert!(
                    reparsed.is_ok(),
                    "skip_sexpr accepted slice that parse_sexpr rejected: {slice:?} -> {reparsed:?}"
                );
            }
            Err(_) => {
                // On error, `skip_sexpr` must leave `rest` untouched.
                prop_assert_eq!(rest, input.as_str());
            }
        }

        // If the whole input parsed as a single S-expression, `skip_sexpr` must
        // agree on the AST and leave only trailing whitespace/comments.
        if let Ok(tree) = parsed {
            let slice = skipped.expect("parse_sexpr succeeded so skip_sexpr must succeed");
            prop_assert_eq!(parse_sexpr(slice).unwrap(), tree);
            let mut trailing = rest;
            prop_assert!(skip_sexpr(&mut trailing).is_err());
        }
    }

    #[test]
    fn prop_balanced_sexpr_tree_round_trips(
        expr in arb_owned_sexpr(),
        leading in arb_ws_or_comment(),
        trailing in arb_ws_or_comment(),
    ) {
        let core = expr.to_sexpr_string();
        let doc = format!("{leading}{core}{trailing}");

        let parsed = parse_sexpr(&doc)
            .expect("formatted balanced S-expression must parse cleanly");
        prop_assert!(
            expr.equals_parsed(&parsed),
            "round-trip mismatch for doc {doc:?}: expected {expr:?}, got {parsed:?}"
        );

        let mut rest = doc.as_str();
        let skipped = skip_sexpr(&mut rest)
            .expect("skip_sexpr must succeed on balanced S-expression");
        prop_assert_eq!(skipped, core.as_str());
        prop_assert_eq!(rest, trailing.as_str());
        prop_assert_eq!(&parse_sexpr(skipped).unwrap(), &parsed);

        // Verify list tag and child lookup invariants against direct slice inspection.
        if let Some(items) = parsed.as_list() {
            prop_assert_eq!(parsed.tag(), items.first().and_then(SExpr::as_atom));
            if let Some(first_child_tag) = items.iter().skip(1).find_map(SExpr::tag) {
                prop_assert!(parsed.find_child(first_child_tag).is_some());
                let count = parsed.children_with_tag(first_child_tag).count();
                let expected_count = items
                    .iter()
                    .skip(1)
                    .filter(|child| child.tag() == Some(first_child_tag))
                    .count();
                prop_assert_eq!(count, expected_count);
            }
        } else {
            prop_assert!(parsed.tag().is_none());
        }
    }

    #[test]
    fn prop_quoted_string_escape_round_trip_and_cow_borrowing(raw in arb_quoted_string()) {
        let formatted = OwnedSExpr::QuotedAtom(raw.clone()).to_sexpr_string();
        let parsed = parse_sexpr(&formatted).expect("quoted atom must parse cleanly");

        let has_escape = raw
            .chars()
            .any(|c| matches!(c, '"' | '\\' | '\n' | '\r' | '\t'));
        match &parsed {
            SExpr::Atom(Cow::Borrowed(s)) => {
                prop_assert!(!has_escape, "escaped string unexpectedly borrowed");
                prop_assert_eq!(*s, raw.as_str());
            }
            SExpr::Atom(Cow::Owned(s)) => {
                prop_assert!(has_escape, "unescaped string unexpectedly allocated");
                prop_assert_eq!(s.as_str(), raw.as_str());
            }
            SExpr::List(_) => prop_assert!(false, "expected atom, got list"),
        }
    }
}

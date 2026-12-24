use std::collections::BTreeMap;
use std::fmt;

/// Lightweight zero-dependency JSON value (used for `.kicad_pro` and fixture manifests).
#[derive(Clone, Debug, PartialEq)]
pub enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(BTreeMap<String, JsonValue>),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct JsonError {
    pub offset: usize,
    pub message: String,
}

impl fmt::Display for JsonError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "JSON parse error at byte {}: {}",
            self.offset, self.message
        )
    }
}

impl std::error::Error for JsonError {}

impl JsonValue {
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(n) => Some(*n),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(s) => Some(s.as_str()),
            _ => None,
        }
    }

    pub fn as_array(&self) -> Option<&[JsonValue]> {
        match self {
            Self::Array(arr) => Some(arr.as_slice()),
            _ => None,
        }
    }

    pub fn as_object(&self) -> Option<&BTreeMap<String, JsonValue>> {
        match self {
            Self::Object(map) => Some(map),
            _ => None,
        }
    }

    pub fn get(&self, key: &str) -> Option<&JsonValue> {
        self.as_object()?.get(key)
    }

    /// Traverse a nested path of object keys.
    pub fn get_path(&self, keys: &[&str]) -> Option<&JsonValue> {
        let mut cur = self;
        for &k in keys {
            cur = cur.get(k)?;
        }
        Some(cur)
    }
}

/// Maximum allowed nesting depth for JSON arrays and objects (matches `serde_json`).
const MAX_DEPTH: usize = 128;

struct Parser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
        }
    }

    fn err(&self, msg: impl Into<String>) -> JsonError {
        JsonError {
            offset: self.pos,
            message: msg.into(),
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() {
            match self.bytes[self.pos] {
                b' ' | b'\t' | b'\r' | b'\n' => self.pos += 1,
                _ => break,
            }
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn parse_value(&mut self, depth: usize) -> Result<JsonValue, JsonError> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.parse_object(depth),
            Some(b'[') => self.parse_array(depth),
            Some(b'"') => self.parse_string().map(JsonValue::String),
            Some(b't') => self.parse_literal("true", JsonValue::Bool(true)),
            Some(b'f') => self.parse_literal("false", JsonValue::Bool(false)),
            Some(b'n') => self.parse_literal("null", JsonValue::Null),
            Some(b'-' | b'0'..=b'9') => self.parse_number(),
            Some(ch) => Err(self.err(format!("unexpected character '{}'", ch as char))),
            None => Err(self.err("unexpected end of JSON input")),
        }
    }

    fn parse_literal(&mut self, lit: &str, val: JsonValue) -> Result<JsonValue, JsonError> {
        if self.src[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(val)
        } else {
            Err(self.err(format!("expected '{lit}'")))
        }
    }

    fn parse_hex4(&mut self) -> Result<u16, JsonError> {
        let bytes = self
            .bytes
            .get(self.pos..self.pos + 4)
            .ok_or_else(|| self.err("incomplete \\u escape"))?;
        let mut code: u16 = 0;
        for &b in bytes {
            let digit = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return Err(self.err("invalid \\u hex digits")),
            };
            code = (code << 4) + u16::from(digit);
        }
        self.pos += 4;
        Ok(code)
    }

    fn parse_unicode_escape(&mut self) -> Result<char, JsonError> {
        let code = self.parse_hex4()?;
        match code {
            0xD800..=0xDBFF => {
                if self.bytes.get(self.pos..self.pos + 2) != Some(b"\\u") {
                    return Err(self.err("unpaired high surrogate"));
                }
                self.pos += 2;
                let low = self.parse_hex4()?;
                if !(0xDC00..=0xDFFF).contains(&low) {
                    return Err(self.err("expected low surrogate after high surrogate"));
                }
                let combined =
                    0x10000 + ((u32::from(code) - 0xD800) << 10) + (u32::from(low) - 0xDC00);
                char::from_u32(combined).ok_or_else(|| self.err("invalid Unicode scalar value"))
            }
            0xDC00..=0xDFFF => Err(self.err("unexpected lone low surrogate")),
            _ => char::from_u32(u32::from(code))
                .ok_or_else(|| self.err("invalid Unicode scalar value")),
        }
    }

    fn parse_string(&mut self) -> Result<String, JsonError> {
        if self.peek() != Some(b'"') {
            return Err(self.err("expected '\"'"));
        }
        self.pos += 1;
        let mut out = String::new();
        while self.pos < self.bytes.len() {
            let b = self.bytes[self.pos];
            match b {
                b'"' => {
                    self.pos += 1;
                    return Ok(out);
                }
                b'\\' => {
                    self.pos += 1;
                    let esc = self
                        .peek()
                        .ok_or_else(|| self.err("unterminated escape sequence"))?;
                    self.pos += 1;
                    match esc {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => out.push(self.parse_unicode_escape()?),
                        other => {
                            return Err(self.err(format!("invalid escape \\{}", other as char)));
                        }
                    }
                }
                _ => {
                    let ch = self.src[self.pos..].chars().next().unwrap();
                    out.push(ch);
                    self.pos += ch.len_utf8();
                }
            }
        }
        Err(self.err("unterminated string"))
    }

    fn parse_number(&mut self) -> Result<JsonValue, JsonError> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        while matches!(self.peek(), Some(b'0'..=b'9')) {
            self.pos += 1;
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        let slice = &self.src[start..self.pos];
        let n = slice
            .parse::<f64>()
            .map_err(|_| self.err(format!("invalid number '{slice}'")))?;
        Ok(JsonValue::Number(n))
    }

    fn parse_array(&mut self, depth: usize) -> Result<JsonValue, JsonError> {
        let next_depth = depth + 1;
        if next_depth > MAX_DEPTH {
            return Err(self.err("maximum JSON nesting depth exceeded"));
        }
        self.pos += 1; // '['
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            items.push(self.parse_value(next_depth)?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b']') => {
                    self.pos += 1;
                    return Ok(JsonValue::Array(items));
                }
                _ => return Err(self.err("expected ',' or ']' in array")),
            }
        }
    }

    fn parse_object(&mut self, depth: usize) -> Result<JsonValue, JsonError> {
        let next_depth = depth + 1;
        if next_depth > MAX_DEPTH {
            return Err(self.err("maximum JSON nesting depth exceeded"));
        }
        self.pos += 1; // '{'
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(JsonValue::Object(map));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.skip_ws();
            if self.peek() != Some(b':') {
                return Err(self.err("expected ':' after object key"));
            }
            self.pos += 1;
            let val = self.parse_value(next_depth)?;
            map.insert(key, val);
            self.skip_ws();
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(JsonValue::Object(map));
                }
                _ => return Err(self.err("expected ',' or '}' in object")),
            }
        }
    }
}

/// Parse a JSON document string into a `JsonValue`.
///
/// # Examples
///
/// ```
/// use pcb_io::{JsonValue, parse_json};
///
/// let value = parse_json(r#"{"rules": {"min_clearance": 0.15}, "strict": true}"#).unwrap();
/// assert_eq!(
///     value.get_path(&["rules", "min_clearance"]).and_then(JsonValue::as_f64),
///     Some(0.15),
/// );
/// assert_eq!(value.get("strict").and_then(JsonValue::as_bool), Some(true));
/// ```
pub fn parse_json(src: &str) -> Result<JsonValue, JsonError> {
    let mut parser = Parser::new(src);
    let val = parser.parse_value(0)?;
    parser.skip_ws();
    if parser.pos != parser.bytes.len() {
        return Err(parser.err("unexpected trailing content after JSON value"));
    }
    Ok(val)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nested_arrays(depth: usize, inner: &str) -> String {
        format!("{}{inner}{}", "[".repeat(depth), "]".repeat(depth))
    }

    fn nested_objects(depth: usize, inner: &str) -> String {
        format!("{}{inner}{}", "{\"a\":".repeat(depth), "}".repeat(depth))
    }

    #[test]
    fn parses_kicad_pro_snippet() {
        let s = r#"{
            "board": {
                "design_settings": {
                    "rules": {
                        "min_track_width": 0.15,
                        "min_clearance": 0.15,
                        "min_via_diameter": 0.45
                    }
                }
            },
            "tags": ["a", "b"],
            "enabled": true
        }"#;
        let val = parse_json(s).unwrap();
        let w = val
            .get_path(&["board", "design_settings", "rules", "min_track_width"])
            .and_then(JsonValue::as_f64);
        assert_eq!(w, Some(0.15));
        assert_eq!(val.get("enabled").and_then(JsonValue::as_bool), Some(true));
    }

    #[test]
    fn nesting_depth_arrays_boundary() {
        assert!(parse_json(&nested_arrays(MAX_DEPTH, "")).is_ok());
        assert!(parse_json(&nested_arrays(MAX_DEPTH, "1")).is_ok());

        let err = parse_json(&nested_arrays(MAX_DEPTH + 1, "")).unwrap_err();
        assert_eq!(err.offset, MAX_DEPTH);
        assert!(err.message.contains("depth"), "unexpected error: {err}");

        assert!(parse_json(&nested_arrays(MAX_DEPTH + 1, "1")).is_err());
        assert!(parse_json(&nested_arrays(10_000, "")).is_err());
    }

    #[test]
    fn nesting_depth_objects_boundary() {
        assert!(parse_json(&nested_objects(MAX_DEPTH - 1, "{}")).is_ok());
        assert!(parse_json(&nested_objects(MAX_DEPTH, "1")).is_ok());

        let err = parse_json(&nested_objects(MAX_DEPTH, "{}")).unwrap_err();
        assert_eq!(err.offset, 5 * MAX_DEPTH);
        assert!(err.message.contains("depth"), "unexpected error: {err}");

        let err = parse_json(&nested_objects(MAX_DEPTH + 1, "1")).unwrap_err();
        assert_eq!(err.offset, 5 * MAX_DEPTH);
        assert!(err.message.contains("depth"), "unexpected error: {err}");
    }

    #[test]
    fn nesting_depth_mixed_and_siblings() {
        // Alternating array/object nesting at exact MAX_DEPTH succeeds.
        let mut open = String::new();
        let mut close = String::new();
        for i in 0..MAX_DEPTH {
            if i % 2 == 0 {
                open.push('[');
                close.push(']');
            } else {
                open.push_str("{\"k\":");
                close.push('}');
            }
        }
        let close_rev: String = close.chars().rev().collect();
        let exact = format!("{open}0{close_rev}");
        assert!(parse_json(&exact).is_ok());

        let err = parse_json(&format!("{open}[]{close_rev}")).unwrap_err();
        assert!(err.message.contains("depth"), "unexpected error: {err}");

        let err = parse_json(&format!("{open}{{}}{close_rev}")).unwrap_err();
        assert!(err.message.contains("depth"), "unexpected error: {err}");

        // Sibling subtrees each reaching MAX_DEPTH do not accumulate depth.
        let arr_branch = nested_arrays(MAX_DEPTH - 1, "0");
        assert!(parse_json(&format!("[{arr_branch},{arr_branch}]")).is_ok());

        let obj_branch = nested_objects(MAX_DEPTH - 1, "0");
        assert!(parse_json(&format!(r#"{{"x":{obj_branch},"y":{obj_branch}}}"#)).is_ok());
    }

    #[test]
    fn decodes_valid_surrogate_pairs_and_bmp_escapes() {
        assert_eq!(
            parse_json(r#""\uD83D\uDE00""#).unwrap().as_str(),
            Some("😀")
        );
        assert_eq!(parse_json(r#""\uD834\uDD1E""#).unwrap().as_str(), Some("𝄞"));
        // Lowercase hex digits and surrounding text / escapes.
        assert_eq!(
            parse_json(r#""hi \ud83d\ude00\n\uD834\uDD1E!\u0041\u00e9""#)
                .unwrap()
                .as_str(),
            Some("hi 😀\n𝄞!Aé")
        );
        // Exact surrogate pair boundaries (U+10000 and U+10FFFF) and adjacent BMP boundaries.
        assert_eq!(
            parse_json(r#""\uD800\uDC00\uDBFF\uDFFF\uD7FF\uE000""#)
                .unwrap()
                .as_str(),
            Some("\u{10000}\u{10FFFF}\u{D7FF}\u{E000}")
        );
        // Surrogate pair inside an object key.
        let obj = parse_json(r#"{"\uD83D\uDE00": "\uD834\uDD1E"}"#).unwrap();
        assert_eq!(obj.get("😀").and_then(JsonValue::as_str), Some("𝄞"));
    }

    #[test]
    fn rejects_invalid_and_unpaired_surrogates() {
        let invalid_cases = [
            // Unpaired high surrogate followed by ordinary characters or multi-byte UTF-8.
            (r#""\uD83Dabc""#, "unpaired high surrogate"),
            (r#""\uD83D😀""#, "unpaired high surrogate"),
            // High surrogate at end of string or end of input.
            (r#""\uD83D""#, "unpaired high surrogate"),
            (r#""\uD83D"#, "unpaired high surrogate"),
            // High surrogate followed by non-low-surrogate \uXXXX (BMP, high surrogate, boundary).
            (r#""\uD83D\u0041""#, "expected low surrogate"),
            (r#""\uD83D\uD83D\uDE00""#, "expected low surrogate"),
            (r#""\uD83D\uDBFF""#, "expected low surrogate"),
            (r#""\uD83D\uE000""#, "expected low surrogate"),
            // High surrogate followed by backslash that is not \u.
            (r#""\uD83D\n""#, "unpaired high surrogate"),
            (r#""\uD83D\\uDE00""#, "unpaired high surrogate"),
            (r#""\uD83D\"#, "unpaired high surrogate"),
            // High surrogate followed by truncated or invalid \u escape.
            (r#""\uD83D\u"#, "incomplete \\u escape"),
            (r#""\uD83D\u""#, "incomplete \\u escape"),
            (r#""\uD83D\uDE""#, "incomplete \\u escape"),
            (r#""\uD83D\uDE0""#, "invalid \\u hex digits"),
            (r#""\uD83D\uZZZZ""#, "invalid \\u hex digits"),
            // Lone low surrogates (boundaries and middle) and reversed pair.
            (r#""\uDC00""#, "lone low surrogate"),
            (r#""\uDE00""#, "lone low surrogate"),
            (r#""\uDFFF""#, "lone low surrogate"),
            (r#""\uDE00\uD83D""#, "lone low surrogate"),
            // Lone surrogate in object key.
            (r#"{"\uD83D": 1}"#, "unpaired high surrogate"),
            // Leading '+' or multi-byte UTF-8 must not be accepted in \uXXXX.
            (r#""\u+041""#, "invalid \\u hex digits"),
            (r#""\u0é0""#, "invalid \\u hex digits"),
        ];

        for (case, expected_substr) in invalid_cases {
            let err = parse_json(case)
                .expect_err(&format!("expected error for invalid JSON string: {case}"));
            assert!(
                err.message.contains(expected_substr),
                "case {case}: expected message containing {expected_substr:?}, got {err}"
            );
        }
    }

    #[test]
    fn json_numbers_arrays_and_error_display() {
        let v = parse_json(r#"[-42, 3.5e+2, -1.25E-1, 0]"#).unwrap();
        let arr = v.as_array().unwrap();
        assert_eq!(arr.len(), 4);
        assert_eq!(arr[0].as_f64(), Some(-42.0));
        assert_eq!(arr[1].as_f64(), Some(350.0));
        assert!((arr[2].as_f64().unwrap() + 0.125).abs() < 1e-12);
        assert_eq!(arr[3].as_f64(), Some(0.0));
        assert!(arr[0].as_array().is_none());

        let err = parse_json("{").unwrap_err();
        let rendered = format!("{err}");
        assert!(rendered.contains("JSON parse error"));
    }
}

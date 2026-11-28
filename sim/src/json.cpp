#include "romi_sim/json.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

namespace romi_sim {

namespace {

struct Parser {
  const std::string& s;
  size_t i;
  std::string err;
  explicit Parser(const std::string& text) : s(text), i(0) {}

  void ws() { while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\r' || s[i] == '\n')) ++i; }
  bool fail(const char* m) { if (err.empty()) err = m; return false; }

  bool value(Json* out, int depth) {
    if (depth > 32) return fail("nesting too deep");
    ws();
    if (i >= s.size()) return fail("unexpected end");
    const char c = s[i];
    if (c == '{') return object(out, depth);
    if (c == '[') return array(out, depth);
    if (c == '"') { out->type = Json::String; return string(&out->str); }
    if (s.compare(i, 4, "true") == 0) { i += 4; *out = Json::make_bool(true); return true; }
    if (s.compare(i, 5, "false") == 0) { i += 5; *out = Json::make_bool(false); return true; }
    if (s.compare(i, 4, "null") == 0) { i += 4; *out = Json(); return true; }
    return number(out);
  }

  bool number(Json* out) {
    const char* start = s.c_str() + i;
    char* end = nullptr;
    const double v = strtod(start, &end);
    if (end == start) return fail("bad value");
    i += static_cast<size_t>(end - start);
    *out = Json::make_num(v);
    return true;
  }

  bool string(std::string* out) {
    ++i;  // opening quote
    out->clear();
    while (i < s.size()) {
      const char c = s[i++];
      if (c == '"') return true;
      if (c != '\\') { out->push_back(c); continue; }
      if (i >= s.size()) break;
      const char e = s[i++];
      switch (e) {
        case 'n': out->push_back('\n'); break;
        case 't': out->push_back('\t'); break;
        case 'r': out->push_back('\r'); break;
        case 'b': out->push_back('\b'); break;
        case 'f': out->push_back('\f'); break;
        case 'u': {
          if (i + 4 > s.size()) return fail("bad escape");
          const unsigned long cp = strtoul(s.substr(i, 4).c_str(), nullptr, 16);
          i += 4;
          if (cp < 0x80) out->push_back(static_cast<char>(cp));
          else if (cp < 0x800) {
            out->push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
          } else {
            out->push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out->push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out->push_back(static_cast<char>(0x80 | (cp & 0x3F)));
          }
          break;
        }
        default: out->push_back(e);  // " \ /
      }
    }
    return fail("unterminated string");
  }

  bool array(Json* out, int depth) {
    ++i;
    out->type = Json::Array;
    ws();
    if (i < s.size() && s[i] == ']') { ++i; return true; }
    for (;;) {
      Json v;
      if (!value(&v, depth + 1)) return false;
      out->arr.push_back(v);
      ws();
      if (i < s.size() && s[i] == ',') { ++i; continue; }
      if (i < s.size() && s[i] == ']') { ++i; return true; }
      return fail("expected , or ]");
    }
  }

  bool object(Json* out, int depth) {
    ++i;
    out->type = Json::Object;
    ws();
    if (i < s.size() && s[i] == '}') { ++i; return true; }
    for (;;) {
      ws();
      if (i >= s.size() || s[i] != '"') return fail("expected key");
      std::string key;
      if (!string(&key)) return false;
      ws();
      if (i >= s.size() || s[i] != ':') return fail("expected :");
      ++i;
      Json v;
      if (!value(&v, depth + 1)) return false;
      out->obj[key] = v;
      ws();
      if (i < s.size() && s[i] == ',') { ++i; continue; }
      if (i < s.size() && s[i] == '}') { ++i; return true; }
      return fail("expected , or }");
    }
  }
};

void dump_string(const std::string& v, std::string* out) {
  out->push_back('"');
  for (size_t k = 0; k < v.size(); ++k) {
    const unsigned char c = static_cast<unsigned char>(v[k]);
    switch (c) {
      case '"': *out += "\\\""; break;
      case '\\': *out += "\\\\"; break;
      case '\n': *out += "\\n"; break;
      case '\r': *out += "\\r"; break;
      case '\t': *out += "\\t"; break;
      default:
        if (c < 0x20) { char b[8]; snprintf(b, sizeof(b), "\\u%04x", c); *out += b; }
        else out->push_back(static_cast<char>(c));
    }
  }
  out->push_back('"');
}

void dump_into(const Json& j, std::string* out) {
  switch (j.type) {
    case Json::Null: *out += "null"; break;
    case Json::Bool: *out += j.b ? "true" : "false"; break;
    case Json::Number: {
      char b[40];
      if (!std::isfinite(j.num)) snprintf(b, sizeof(b), "null");
      else if (j.num == floor(j.num) && fabs(j.num) < 1e15) snprintf(b, sizeof(b), "%.0f", j.num);
      else snprintf(b, sizeof(b), "%.9g", j.num);
      *out += b;
      break;
    }
    case Json::String: dump_string(j.str, out); break;
    case Json::Array: {
      out->push_back('[');
      for (size_t k = 0; k < j.arr.size(); ++k) {
        if (k) out->push_back(',');
        dump_into(j.arr[k], out);
      }
      out->push_back(']');
      break;
    }
    case Json::Object: {
      out->push_back('{');
      bool first = true;
      for (std::map<std::string, Json>::const_iterator it = j.obj.begin(); it != j.obj.end(); ++it) {
        if (!first) out->push_back(',');
        first = false;
        dump_string(it->first, out);
        out->push_back(':');
        dump_into(it->second, out);
      }
      out->push_back('}');
      break;
    }
  }
}

}  // namespace

std::string Json::dump() const {
  std::string out;
  dump_into(*this, &out);
  return out;
}

bool json_parse(const std::string& text, Json* out, std::string* error) {
  Parser p(text);
  Json v;
  if (!p.value(&v, 0)) { if (error) *error = p.err; return false; }
  p.ws();
  if (p.i != text.size()) { if (error) *error = "trailing characters"; return false; }
  *out = v;
  return true;
}

}  // namespace romi_sim

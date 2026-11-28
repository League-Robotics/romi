// Minimal JSON reader for the shared vector file (tests only; uses the heap).
// Supports objects, arrays, strings (no \u escapes beyond ASCII), integers,
// true/false/null.
#ifndef ROMI_TESTS_MINIJSON_H
#define ROMI_TESTS_MINIJSON_H

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace minijson {

struct Value {
  enum Kind { Null, Bool, Int, Str, Arr, Obj } kind = Null;
  long long i = 0;
  std::string s;
  std::vector<Value> a;
  std::map<std::string, Value> o;
  const Value& at(const std::string& k) const {
    std::map<std::string, Value>::const_iterator it = o.find(k);
    if (it == o.end()) throw std::runtime_error("missing key " + k);
    return it->second;
  }
  bool has(const std::string& k) const { return o.find(k) != o.end(); }
};

class Parser {
 public:
  explicit Parser(const std::string& t) : t_(t), p_(0) {}
  Value parse() { Value v = value(); ws(); return v; }

 private:
  const std::string& t_;
  size_t p_;
  void ws() { while (p_ < t_.size() && (t_[p_] == ' ' || t_[p_] == '\n' || t_[p_] == '\t' || t_[p_] == '\r')) ++p_; }
  void expect(char c) {
    ws();
    if (p_ >= t_.size() || t_[p_] != c) throw std::runtime_error(std::string("expected ") + c);
    ++p_;
  }
  std::string str() {
    expect('"');
    std::string r;
    while (t_[p_] != '"') {
      if (t_[p_] == '\\') { ++p_; char c = t_[p_++]; r += (c == 'n') ? '\n' : c; }
      else r += t_[p_++];
    }
    ++p_;
    return r;
  }
  Value value() {
    ws();
    Value v;
    char c = t_[p_];
    if (c == '{') {
      v.kind = Value::Obj; ++p_; ws();
      if (t_[p_] == '}') { ++p_; return v; }
      for (;;) {
        std::string k = str(); expect(':'); v.o[k] = value(); ws();
        if (t_[p_] == ',') { ++p_; continue; }
        expect('}'); break;
      }
    } else if (c == '[') {
      v.kind = Value::Arr; ++p_; ws();
      if (t_[p_] == ']') { ++p_; return v; }
      for (;;) {
        v.a.push_back(value()); ws();
        if (t_[p_] == ',') { ++p_; continue; }
        expect(']'); break;
      }
    } else if (c == '"') {
      v.kind = Value::Str; v.s = str();
    } else if (t_.compare(p_, 4, "true") == 0) { v.kind = Value::Bool; v.i = 1; p_ += 4; }
    else if (t_.compare(p_, 5, "false") == 0) { v.kind = Value::Bool; p_ += 5; }
    else if (t_.compare(p_, 4, "null") == 0) { p_ += 4; }
    else {
      char* end = 0;
      v.kind = Value::Int; v.i = std::strtoll(t_.c_str() + p_, &end, 10);
      if (end == t_.c_str() + p_) throw std::runtime_error("bad json number");
      p_ = static_cast<size_t>(end - t_.c_str());
    }
    return v;
  }
};

inline Value load_file(const std::string& path) {
  std::ifstream f(path.c_str());
  if (!f) throw std::runtime_error("cannot open " + path);
  std::stringstream ss; ss << f.rdbuf();
  std::string text = ss.str();
  return Parser(text).parse();
}

}  // namespace minijson

#endif

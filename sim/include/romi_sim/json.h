// romi_sim/json.h -- the little JSON the control channel needs: parse one
// object per line, serialise values. Numbers are doubles.
#ifndef ROMI_SIM_JSON_H
#define ROMI_SIM_JSON_H

#include <map>
#include <string>
#include <vector>

namespace romi_sim {

struct Json {
  enum Type { Null, Bool, Number, String, Array, Object };
  Type type = Null;
  bool b = false;
  double num = 0;
  std::string str;
  std::vector<Json> arr;
  std::map<std::string, Json> obj;

  static Json make_null() { return Json(); }
  static Json make_bool(bool v) { Json j; j.type = Bool; j.b = v; return j; }
  static Json make_num(double v) { Json j; j.type = Number; j.num = v; return j; }
  static Json make_str(const std::string& s) { Json j; j.type = String; j.str = s; return j; }

  bool is_object() const { return type == Object; }
  const Json* get(const std::string& key) const {
    std::map<std::string, Json>::const_iterator it = obj.find(key);
    return it == obj.end() ? nullptr : &it->second;
  }

  // Serialise compactly on one line.
  std::string dump() const;
};

// Parse `text`; returns false (and fills `error`) on malformed input.
bool json_parse(const std::string& text, Json* out, std::string* error);

}  // namespace romi_sim

#endif  // ROMI_SIM_JSON_H

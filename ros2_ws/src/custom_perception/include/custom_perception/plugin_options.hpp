#pragma once

#include <initializer_list>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

namespace custom_perception
{
inline void validate_option_names(
  const YAML::Node & options, std::initializer_list<const char *> allowed)
{
  if (!options || options.IsNull()) {return;}
  if (!options.IsMap()) {throw std::invalid_argument("Plugin options must be a mapping");}
  for (const auto & item : options) {
    const auto name = item.first.as<std::string>();
    bool found = false;
    for (const auto * candidate : allowed) {
      if (name == candidate) {found = true; break;}
    }
    if (!found) {throw std::invalid_argument("Unknown plugin option: " + name);}
  }
}
}  // namespace custom_perception

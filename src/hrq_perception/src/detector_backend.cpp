#include "hrq_perception/detector_backend.hpp"

#include <map>
#include <stdexcept>
#include <utility>

namespace hrq_perception
{

namespace
{

/// All backends by name. Function-local static: safe to use from other files' static
/// initialisers.
std::map<std::string, BackendFactory> & registry()
{
  static std::map<std::string, BackendFactory> backends;
  return backends;
}

}  // namespace

bool register_backend(const std::string & name, BackendFactory factory)
{
  registry()[name] = std::move(factory);
  return true;
}

std::unique_ptr<DetectorBackend> create_backend(const std::string & name)
{
  const auto found = registry().find(name);
  if (found == registry().end()) {
    std::string known;
    for (const auto & entry : registry()) {
      known += (known.empty() ? "" : ", ") + entry.first;
    }
    throw std::invalid_argument("unknown backend '" + name + "' (known: " + known + ")");
  }
  return found->second();
}

}  // namespace hrq_perception

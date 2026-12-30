// Minimal "--name value" command line parsing shared by the programs.
#pragma once

#include <cstdlib>
#include <iostream>
#include <map>
#include <string>
#include <vector>

class Args {
 public:
  Args(int argc, char** argv, const std::map<std::string, std::string>& defaults, const std::string& help)
      : values_(defaults) {
    for (int i = 1; i < argc; ++i) {
      std::string name = argv[i];
      if (name == "--help" || name == "-h") {
        std::cout << help << "\noptions (default):\n";
        for (const auto& [k, v] : defaults) std::cout << "  --" << k << " (" << v << ")\n";
        std::cout << "  --set section.key=value   repeatable, controller and plant\n"
                     "  --plant section.key=value repeatable, plant only (simulation)\n";
        std::exit(0);
      }
      if (name.rfind("--", 0) != 0 || i + 1 >= argc) fail("expected --option value, got " + name);
      name = name.substr(2);
      const std::string value = argv[++i];
      if (name == "set") {
        set.push_back(value);
      } else if (name == "plant") {
        plant.push_back(value);
      } else if (values_.count(name)) {
        values_[name] = value;
      } else {
        fail("unknown option --" + name);
      }
    }
  }

  const std::string& str(const std::string& name) const { return values_.at(name); }
  double num(const std::string& name) const {
    try {
      return std::stod(values_.at(name));
    } catch (const std::exception&) {
      fail("--" + name + " needs a number");
    }
  }

  std::vector<std::string> set, plant;

 private:
  [[noreturn]] static void fail(const std::string& message) {
    std::cerr << message << " (see --help)\n";
    std::exit(2);
  }
  std::map<std::string, std::string> values_;
};

#pragma once

#include <gtest/gtest.h>

#include "hopstan/params.hpp"

inline hopstan::ParamFile nominal_file() { return hopstan::ParamFile::load(PARAMS_FILE); }
inline hopstan::Params nominal() { return hopstan::Params::from(nominal_file()); }

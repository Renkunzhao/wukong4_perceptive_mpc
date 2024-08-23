/*
 * MotionPhaseDefinition.h
 *
 *  Created on: Nov 16, 2017
 *      Author: farbod
 */

#pragma once

#include <iostream>
#include <map>
#include <string>
#include <vector>

#include <boost/property_tree/info_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <ocs2_core/misc/LoadData.h>

#include "ocs2_switched_model_interface/core/SwitchedModel.h"

namespace switched_model {

enum ModeNumber {  // {L, R}
  FLY = 0,
  L = 1,
  R = 2,
  STANCE = 3,
};

inline contact_flag_t modeNumber2StanceLeg(const size_t& modeNumber) {
  contact_flag_t stanceLegs;  // {LF, RF, LH, RH}

  switch (modeNumber) {
    case 0:
      stanceLegs = contact_flag_t{false, false};
      break;  // 0:  0-leg-stance
    case 1:
      stanceLegs = contact_flag_t{true, false};
      break;  // 1:  L
    case 2:
      stanceLegs = contact_flag_t{false, true};
      break;  // 2:  R
    case 3:
      stanceLegs = contact_flag_t{true, true};
      break;  // 3:  2-leg-stance
  }

  return stanceLegs;
}

inline size_t stanceLeg2ModeNumber(const contact_flag_t& stanceLegs) {
  return static_cast<size_t>(stanceLegs[0]) + 2 * static_cast<size_t>(stanceLegs[1]);
}

inline std::string modeNumber2String(const size_t& modeNumber) {
  // build the map from mode number to name
  std::map<size_t, std::string> modeToName;
  modeToName[FLY] = "FLY";
  modeToName[L] = "L";
  modeToName[R] = "R";
  modeToName[STANCE] = "STANCE";

  return modeToName[modeNumber];
}

inline size_t string2ModeNumber(const std::string& modeString) {
  // build the map from name to mode number
  std::map<std::string, size_t> nameToMode;
  nameToMode["FLY"] = FLY;
  nameToMode["L"] = L;
  nameToMode["R"] = R;
  nameToMode["STANCE"] = STANCE;

  return nameToMode[modeString];
}

}  // end of namespace switched_model

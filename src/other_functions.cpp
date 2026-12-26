#ifndef other_functions_cpp
#define other_functions_cpp

#include "pros/optical.hpp"
#include "globals.hpp"
#include "localization.hpp"
#include "piston.cpp"
#include "pros/colors.hpp"
#include "pros/screen.h"
#include "pros/screen.hpp"
#include <cstring>


#include <cmath>
#include <cstdint>

inline int getObject() {
   if(colourSort.get_proximity() > 110) {
      if(colourSort.get_saturation() > 0.41) {
         // pin
         if(colourSort.get_hue() > 180 && colourSort.get_hue() < 230 ) {
            return Object::BLUE;
         }
         if(colourSort.get_hue() > 30 && colourSort.get_hue() < 75 ) {
            return Object::YELLOW;
         }
         if(colourSort.get_hue() > 0 && colourSort.get_hue() < 30) {
            return Object::RED;
         }
      } else {
         return Object::NONE;
      }
   } else {
      return Object::NONE;
   }
   return Object::NONE;
}

#endif

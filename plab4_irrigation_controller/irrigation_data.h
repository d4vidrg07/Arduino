// irrigation_data.h - Program of a water line for one day

#ifndef IRRIGATION_DATA_H
#define IRRIGATION_DATA_H

struct time_of_day   { int hh, mm, ss; };
struct watering_time { int mm, ss; };

struct water_line {
  int           state;     // 0 = OFF, 1 = ON all day, 2 = scheduled
  time_of_day   start;     // when it opens (only if state is 2)
  watering_time duration;  // how long it stays open (only if state is 2)
};

#endif

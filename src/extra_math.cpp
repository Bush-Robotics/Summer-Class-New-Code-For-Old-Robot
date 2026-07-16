#include <cmath>

#include "extra_math.hpp"

double sign(double x) {
  if (x < 0.0) {
    return -1.0;
  }
  else if (x > 0.0) {
    return 1.0;
  }
  
  return 0.0;
}

Point Point::rotate(double t) {
    Point new_point;

    new_point.x = x * cos(t) - y * sin(t);
    new_point.y = x * sin(t) + y * cos(t);

    return new_point;
}

Point Point::translate(Point shift) {
    return {x + shift.x, y + shift.y};
}

double Point::distance(Point other) {
    return sqrt(pow(x - other.x, 2) + pow(y - other.y, 2));
}
#ifndef EXTRA_MATH_H
#define EXTRA_MATH_H

double sign(double x);

struct Point {
  double x;
  double y;

  Point rotate(double t);
  Point translate(Point shift);
  double distance(Point other);
};

#endif
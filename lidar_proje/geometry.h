#ifndef GEOMETRY_H
#define GEOMETRY_H

typedef struct {
    float x;
    float y;
} Point;

typedef struct {
    float a;
    float b;
    float c;
} Line;

Line line_from_points(Point p1, Point p2);
float point_to_line_distance(Point p, Line l);
Point intersection(Line l1, Line l2, int* valid);
float angle_between_lines(Line l1, Line l2);
float distance_origin(Point point);

#endif
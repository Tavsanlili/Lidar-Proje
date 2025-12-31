
#include "geometry.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

Line line_from_points(Point p1, Point p2)
{
    Line l;
    l.a = p2.y - p1.y;
    l.b = -(p2.x - p1.x); 
    l.c = -(l.a * p1.x + l.b * p1.y);
    return l;
}
float point_to_line_distance(Point p, Line l)
{
    //Formül: |ax + by + c| / √(a² + b²)
    return fabs(l.a * p.x + l.b * p.y + l.c) / sqrt(l.a*l.a + l.b*l.b);
}
Point intersection(Line l1, Line l2, int* valid)
{
    Point p;

    float determinant = l1.a * l2.b - l1.b * l2.a;

    if(fabs(determinant)<1e-6)  //Determinant 0 ise doğrular paraleldir. Kesişim olmaz.
    {
        *valid = 0;
        p.x = p.y = 0;
    } 
    else  
    {
        *valid = 1;
        p.x = (l2.b * (-l1.c) - l1.b * (-l2.c)) / determinant;
        p.y = (l1.a * (-l2.c) - l2.a * (-l1.c)) / determinant;
    }
    return p;
}
float angle_between_lines(Line l1, Line l2) 
{
    
    float dotProduct = l1.a * l2.a + l1.b * l2.b;
    float magnitude1 = sqrt(l1.a * l1.a + l1.b * l1.b);
    float magnitude2 = sqrt(l2.a * l2.a + l2.b * l2.b);
    
    float cosAngle = dotProduct / (magnitude1 * magnitude2);
    
    // Sınırla
    if (cosAngle > 1.0f) cosAngle = 1.0f;
    if (cosAngle < -1.0f) cosAngle = -1.0f;
    
    // Radyandan dereceye + küçük açıyı bul
    float angleRad = acos(fabs(cosAngle));
    float angleDeg = angleRad * 180.0f / M_PI;
    
    return angleDeg;
}
float distance_origin(Point point) 
{
    //Formülü: d=√(x²+y²)
    return sqrt(point.x*point.x + point.y*point.y);
}
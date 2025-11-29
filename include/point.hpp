#pragma once 

struct Point {
    double x, y;

    Point operator+(const Point& other) const 
    {
        return Point{x + other.x, y + other.y};
    }

    Point& operator+=(const Point& other) 
    {
        x += other.x;
        y += other.y;
        return *this;
    }

    Point operator-(const Point& other) const 
    {
        return Point{x - other.x, y - other.y};
    }

    Point& operator-=(const Point& other) 
    {
        x -= other.x;
        y -= other.y;
        return *this;
    }
};
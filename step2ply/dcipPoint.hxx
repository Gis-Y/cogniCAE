#ifndef FA53A6B4C6F04E75A59AEF7C1FE71357
#define FA53A6B4C6F04E75A59AEF7C1FE71357

struct Point {
        double x;
        double y;
        double z;
        /*bool operator==(const Point& other) const {
                return x == other.x && y == other.y && z == other.z;
        }*/
};

inline bool isPointOnSegment(const Point& p, const Point& a, const Point& b, bool box_check = true) {

        //if ((p.x == a.x && p.y == a.y && p.z == a.z) || (p.x == b.x && p.y == b.y && p.z == b.z)) {
        if ((fabs(p.x - a.x) < 1e-6 && fabs(p.y - a.y) < 1e-6 && fabs(p.z - a.z) < 1e-6) ||
                (fabs(p.x - b.x) < 1e-6 && fabs(p.y - b.y) < 1e-6 && fabs(p.z - b.z) < 1e-6)) 
        {
                return false;
        }

        if (box_check)
        {
                auto xmin = min(a.x, b.x);
                auto xmax = max(a.x, b.x);

                if (p.x < xmin || p.x > xmax) return false;

                auto ymin = min(a.y, b.y);
                auto ymax = max(a.y, b.y);

                if (p.y < ymin || p.y > ymax) return false;

                auto zmin = min(a.z, b.z);
                auto zmax = max(a.z, b.z);

                if (p.z < zmin || p.z > zmax) return false;
        }
        
        // 计算向量 PA 和 PB
        Point vectorPA = { p.x - a.x, p.y - a.y, p.z - a.z };
        Point vectorPB = { p.x - b.x, p.y - b.y, p.z - b.z };
        Point vectorAB = { b.x - a.x, b.y - a.y, b.z - a.z };

        // 计算向量叉积
        double crossProductX = (vectorPA.y * vectorAB.z) - (vectorPA.z * vectorAB.y);
        double crossProductY = (vectorPA.z * vectorAB.x) - (vectorPA.x * vectorAB.z);
        double crossProductZ = (vectorPA.x * vectorAB.y) - (vectorPA.y * vectorAB.x);
        double crossProductMagnitude = std::sqrt(crossProductX * crossProductX + crossProductY * crossProductY + crossProductZ * crossProductZ);
        if (crossProductMagnitude > 0.00001) return false;

        // 计算点积
        double dotProduct = vectorPA.x * vectorAB.x + vectorPA.y * vectorAB.y + vectorPA.z * vectorAB.z;
        if (dotProduct < 0) return false;

        double squaredLengthAB = vectorAB.x * vectorAB.x + vectorAB.y * vectorAB.y + vectorAB.z * vectorAB.z;
        if (dotProduct > squaredLengthAB) return false;

        return true;
}

inline bool operator<(const Point& p1, const Point& p2) {
        if (p1.x < p2.x) return true;
        if (p1.x > p2.x) return false;
        if (p1.y < p2.y) return true;
        if (p1.y > p2.y) return false;
        return p1.z < p2.z;
}

Point crossProduct(const Point& p1, const Point& p2) {
        Point result;
        result.x = p1.y * p2.z - p1.z * p2.y;
        result.y = p1.z * p2.x - p1.x * p2.z;
        result.z = p1.x * p2.y - p1.y * p2.x;
        return result;
}

double triangleArea(const Point& p1, const Point& p2, const Point& p3) {
        Point v1 = { p2.x - p1.x, p2.y - p1.y, p2.z - p1.z };
        Point v2 = { p3.x - p1.x, p3.y - p1.y, p3.z - p1.z };
        Point cross = crossProduct(v1, v2);
        return 0.5 * std::sqrt(cross.x * cross.x + cross.y * cross.y + cross.z * cross.z);
}

struct dcip_border_info_t{
        vector<Point>    pts;
        multimap<double, int> x_index;
        multimap<double, int> y_index;
        multimap<double, int> z_index;
};

#endif // !FA53A6B4C6F04E75A59AEF7C1FE71357


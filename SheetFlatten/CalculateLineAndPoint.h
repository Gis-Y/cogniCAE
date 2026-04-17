#ifndef _CalculateLineLength_hxx
#define _CalculateLineLength_hxx

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
//////////////////////////////////////////////////////////////////////////////////////
// put your codes here
#include <cmath>  // 用于sqrt函数
#include <utility> // For std::pair
#include <iostream>
#include <vector>
#include <limits>
#include <list>
#include <algorithm> // 用于std::min_element
#include <tuple> 
#include <string>
#include <sstream> // 用于std::stod函数
#include <unordered_map> // 哈希表

#include "../DxfRead/DxfCoreData.hxx"
using namespace dxf::core;



class CalculateLineAndPoint
{
public:

    //// 计算两点之间的距离
    double calculateSegmentLength( const std::pair<point_t, point_t> & pair_Point );
    double calculateSegmentLength( const point_t & FirstPoint, const point_t & SecondPoint );
    double calculateSegmentLength( const std::pair<double, double> & FirstPoint, const std::pair<double, double> & SecondPoint );

    //// 计算容器中前 order 个线条的长度总和
    double OrderLineSumLength( const std::vector< std::pair< point_t, point_t > > & vec_Line, int Index0 );
    double OrderLineSumLength( const std::vector< std::tuple< point_t, point_t, std::string > > & vec_Line, int Index0 );

    //// 计算容器内已有线条的长度和
    double calculateLineInVectorLengths(const std::vector< std::tuple< point_t, point_t, std::string > > & vec);
    double calculateLineInVectorLengths(const std::vector< std::pair< point_t, point_t > >& vec);

    //// 计算线段AB绕B点顺时针旋转到BC线段的角度
    double AngleBetweenTheTwoLinesClockwise(const point_t& A, const point_t& B, const point_t& C);
    //// 计算线段AB绕B点逆时针旋转到BC线段的角度
    double AngleBetweenTheTwoLinesCounterclockwise(const point_t& A, const point_t& B, const point_t& C);

    //// 计算线段AB绕B点你是正或者顺时针旋转到BC的角度
    double AngleBetweenTheTwoLinesClockwiseOrCounterclock( const point_t& A, const point_t& B, const point_t& C, const std::string &  ); 

    //// 计算最左、最右、最上、最下四个点
    std::vector<std::pair<double, double>> findExtremePoints(const std::vector<std::pair<double, double>>& vec_Point);
    std::vector<std::pair<double, double>> findExtremePoints(const std::vector<std::pair<point_t, point_t>>& vec_linePoint );
    std::vector<std::pair<double, double>> findExtremePoints(const std::vector< std::tuple< point_t, point_t, std::string > > & vec_DXF_HorizontalLine );

    //// 删除容器中  起始点和终止点 重合的元素
    void RemoveEqualStartEndPoints(std::vector<std::tuple<point_t, point_t, std::string>>& vec_Line);

    ////  删除容器中的重合线条
    void removeIntersectingLines(std::vector<std::tuple<point_t, point_t, std::string>>& vec_Line);

    //// 将万能展开、剖面展开容器里面的点向向右进行平移"PreviousCaseExtremeBottom"个单位
    void Translate_UniversalResult( std::vector<std::tuple<point_t, point_t, std::string>> & vec_CurrentDxfResultLine,
                                    std::vector< std::tuple< point_t, double, std::string > > & vec_CurrentDxfResultCircle,
                                    double PreviousCaseExtremeBottom 
                                );

    //// 将圆弧展开容器里面的点向向下进行平移，平移距离是上一个工况得最底层点得Y值-3000mm
    void Translate_ArcResult( std::vector<std::tuple<point_t, point_t, std::string>> & vec_CurrentDxfResultLine,
                                    std::vector< std::tuple< point_t, double, double, double, std::string > > & vec_CurrentDxfResultArc,
                                    std::vector<std::tuple<point_t, double, std::string>> & vec_CurrentDxfResultCircle,
                                    double PreviousCaseExtremeBottom 
                                );

    //// 计算两条线段的交点，当y值为1.23456，则两条线平行，点的x值是两条线的距离，
    point_t TwoLineIntersectionOrDistance(const std::pair<point_t, point_t>& Line_First, const std::pair<point_t, point_t>& Line_Second);

    //// 计算一条线段的K值，或者与该线段垂直线的K值，但是返回值是个 string，为了适应k值不存的情况
    std::string CalaculateLine_K( const point_t& StartPoint, const point_t& EndPoint );
    std::string CalaculateVerticalLine_K( const point_t& StartPoint, const point_t& EndPoint );

    //// 输入线条K值和线条上的一个点，计算垂直于线条距离参考点1 distance 的两个解，按照 参考点2、参考点1线条 绕 参考点2转动，选择出是顺时针的解还是逆时针的解
    point_t SolutionsForFixedDistancesOfReferencePoints(const std::string & LineK, const point_t & ReferencePoint_1, const double & distance, const point_t ReferencePoint_2, const std::string & Direction);

    //// 把某个点逆时针绕原点转动某个角度变成新的点
    void rotatePoint( point_t& PointData, const double & Angle );
    //// 一个点绕另一个点逆时针旋转一定角度之后变为新得点
    void RotatePoint(point_t & NeedMovePoint, const point_t & ReferencePoint, const double & Angle);

    //// 检查点 ReferencePoint 是否在线段 Line 上；如果在，则返回1，如果不在则返回0
    bool IsPointOnLineSegment(const point_t& LineStartPoint, const point_t& LineEndPoint, const point_t& ReferencePoint);

    //// 让容器内的点朝 x 或者 y 正方向方向整体移动
    void MovePointInVectorPositiveDirection( std::vector< std::pair< point_t, point_t > > & vec_Point, std::string Direction, double Distance );
    //// 让容器内的点朝 x 或者 y 负方向方向整体移动
    void MovePointInVector( std::vector< std::pair< point_t, point_t > > & vec_Point, std::string Direction, double Distance );

    //// 给三个点，前两个点连成线，计算这条线与第三个点之间的垂直距离
    double DistanceBetweenPointAndLine( const point_t& firstPoint, const point_t& secondPoint, const point_t& thirdPoint );

    //// 向靠近参考点的方向移动线段，返回移动之后的点坐标
    std::pair<point_t, point_t> MoveLineToReferencePoint(const std::pair<point_t, point_t>& line, const point_t& ReferencePoint, double Distance);

    //// 颠倒容器内的数据，让第一个变成最后一个，让最后一个变成第一个
    void ReverseDataInVector ( std::vector< std::pair< point_t, point_t> >& vec_Polyline_Point ); 

    //// 计算从线段起始点或者终止点开始距离 Distance 的点的坐标，Distance 要小于线段的长度
    point_t ResultOfFixedDistanceOnlineFromStartOrEnd(point_t StartPoint, point_t EndPoint, double Distance, std::string Kind);

    //// 计算从线段起始点或者终止点开始距离 Distance 的点的坐标，点不在线段内，只是在线段的延长线上
    point_t ResultOfFixedDistanceOnlineFromStartOrEndButNotInLine(point_t StartPoint, point_t EndPoint, double Distance, std::string Kind); 

    //// 计算一个容器的子容器内所有的线条，找到垂直于X轴最左边和最右边的线条，然后将数据存储到容器中
    std::vector< std::pair< std::pair< point_t, point_t >, std::pair< point_t, point_t > > > FindExtremeLineVerticalXAxis( const std::vector< std::vector< std::pair< point_t, point_t > > > & InputVector );

    //// 输入一个线条容器、序号"Index"、线条长度"NewLineLength"，将原本的图形变化为新的线条长度的图形
    std::vector< std::pair<point_t, point_t> > FalseSizeToTrueSize( const std::vector< std::pair<point_t, point_t> > & vec_Line, const int & Index, const double & NewLineLength);

    //// 计算一个点按照按照堆成线对称之后的点
    point_t getSymmetricPoint(const point_t& LineStartPoint, const point_t& LineEndPoint, const point_t& NeedSymmetricPoint);

    // 线与圆的交点计算函数，如果交点不存在，则结果点都设定为{9999, 9999}；如果有一个交点，则第一个点设定为切点，第二个点设定为{9999, 9999}；如果有两个交点，则第一个点设定为x值较小的点，第二个点设定为x值较大的点
    std::pair<point_t, point_t> lineCircleAllIntersectionPoint(const point_t& StartPoint, const point_t& EndPoint, const point_t& CenterPoint, double Radius);

    //// 计算线与圆的交点，如果交点不存在，则返回{ 9999, 9999 }；如果交点存在一个，则返回交点；如果交点有俩，则返回距离"ReferencePoint1"距离最近的交点
    point_t lineAndCircleIntersection(const point_t& ReferencePoint1, const point_t& ReferencePoint2, const point_t& CenterPoint, double Radius);
	
	//// 计算多边形组成的线条是顺时针还是逆时针
	std::string PolygonClockwiseOrCounterclockwise(const std::vector<std::pair<point_t, point_t>>& Input);

    //// 将传入的多边形向内或者向外缩小或者扩大"Resuire"距离
    void EnlargeOrShrinkPolygon( std::vector<std::pair<point_t, point_t>>& InputPloygon, const std::string& ChangeDirection, const double& Resuire);

    //// 计算圆弧的长度
    double CalculateArcLength( const double & ArcRadiu, const double & ArcStartAngle, const double & ArcEndAngle );

    //// 消除容器中线条重合的元素，直接删除
    void DeletRepeatLineIneVector( std::vector< std::tuple< point_t, point_t, std::string > > & InputLine );

    //// 以封闭图形重心点，等比例缩小多边形"ExchangeNumber"倍数
    void ScalePolygon( std::vector<std::pair<point_t, point_t>>& vec_Point, double ExchangeNumber );
    //// 以{0,0}点，等比例缩小多边形"ExchangeNumber"倍数
    void ScaleClosedShape(std::vector<std::pair<point_t, point_t>>& vec_Point, double ExchangeNumber);

    //// 将一段圆弧分解为"Number"段直线
    std::vector< std::pair< point_t, point_t > > ResolveArc( const std::tuple<point_t, double, double, double> & Arc, const int & Nmuber );

    //// 将3个点转变为圆弧，输入的3个点分别是：圆弧的圆心、圆弧的起始端点、圆弧的终止端点
    std::tuple< point_t, double, double, double > MergeArc( const std::tuple<point_t, point_t, point_t> & ArcData );
};
CalculateLineAndPoint class_CalculateLineAndPoint;




//// 计算两点之间的距离
double CalculateLineAndPoint::
calculateSegmentLength( const std::pair<point_t, point_t>& pair_Point ) 
{
    double result = std::sqrt( std::abs( std::pow(pair_Point.second.x - pair_Point.first.x, 2) + std::pow(pair_Point.second.y - pair_Point.first.y, 2) ) );
    return result;
}
double CalculateLineAndPoint::
calculateSegmentLength( const point_t & FirstPoint, const point_t & SecondPoint )
{
    double result = std::sqrt( std::abs( std::pow( FirstPoint.x - SecondPoint.x, 2) + std::pow(FirstPoint.y - SecondPoint.y, 2) ) );
    return result;
}
double CalculateLineAndPoint::
calculateSegmentLength( const std::pair<double, double> & FirstPoint, const std::pair<double, double> & SecondPoint )
{
    double result = std::sqrt( std::abs( std::pow( FirstPoint.first - SecondPoint.first, 2) + std::pow(FirstPoint.second - SecondPoint.second, 2) ) );
    return result;
}





//// 计算容器中前 order 个线条的长度总和
double CalculateLineAndPoint::
OrderLineSumLength( const std::vector< std::pair< point_t, point_t > > & vec_Line, int Index0 )
{
    double SumLength = 0;

    for( int order0 = 0; order0 <= Index0; ++order0 )
    {
        auto Element = vec_Line[order0];
        SumLength =  SumLength + class_CalculateLineAndPoint.calculateSegmentLength( Element );
    }

    return SumLength;
}
double CalculateLineAndPoint::
OrderLineSumLength( const std::vector< std::tuple< point_t, point_t, std::string > > & vec_Line, int Index0 )
{
    double SumLength = 0;

    for( int order0 = 0; order0 <= Index0; ++order0 )
    {
        auto Element = vec_Line[order0];
        SumLength =  SumLength + class_CalculateLineAndPoint.calculateSegmentLength( std::get<0>(Element), std::get<1>(Element) );
    }

    return SumLength;
}







//// 计算容器内已有线条的长度和
double CalculateLineAndPoint::
calculateLineInVectorLengths(const std::vector<std::tuple<point_t, point_t, std::string>>& vec)
{
    double SumLength = 0;

    // 计算长度
    for (const auto& [p1, p2, _] : vec)
    {
        double CurrentLineLength = std::sqrt(std::abs( std::pow(p2.x - p1.x, 2) + std::pow(p2.y - p1.y, 2) ) );
        SumLength = SumLength + CurrentLineLength;
    }
    return SumLength;
}
double CalculateLineAndPoint::
calculateLineInVectorLengths(const std::vector< std::pair< point_t, point_t > >& vec)
{
    double SumLength = 0;

    // 计算长度
    for (const auto& [p1, p2] : vec)
    {
        double CurrentLineLength = std::sqrt(std::abs( std::pow(p2.x - p1.x, 2) + std::pow(p2.y - p1.y, 2) ) );
        SumLength = SumLength + CurrentLineLength;
    }
    return SumLength;
}







//// 计算线段AB绕B点顺时针旋转到BC线段的角度
// 辅助函数：计算两个向量的叉积，对于2D向量，叉积的z分量可以用来确定向量之间的旋转方向
double crossProduct_AngleBetweenTheTwoLinesClockwise(const point_t& a, const point_t& b)
{
    return a.x * b.y - a.y * b.x;
}
// 辅助函数，计算两个向量的点积
double dotProduct_AngleBetweenTheTwoLinesClockwise(const point_t& a, const point_t& b)
{
    return a.x * b.x + a.y * b.y;
}
double CalculateLineAndPoint::AngleBetweenTheTwoLinesClockwise(const point_t& A, const point_t& B, const point_t& C)
{
    // 计算向量AB和BC
    point_t AB = { A.x - B.x, A.y - B.y };
    point_t BC = { C.x - B.x, C.y - B.y };
    // 计算叉积的z分量，如果叉积为正，则BC在AB的顺时针方向
    double cross = crossProduct_AngleBetweenTheTwoLinesClockwise(AB, BC);
    // 计算向量AB和BC的长度
    double AB_length = std::sqrt(std::abs( AB.x * AB.x + AB.y * AB.y) );
    double BC_length = std::sqrt(std::abs( BC.x * BC.x + BC.y * BC.y) );
    // 确保AB和BC不都是零向量
    if (AB_length == 0 || BC_length == 0) {
        return 0; // 如果其中一个向量是零向量，那么无法定义旋转角度
    }
    // 计算夹角的余弦值
    double cosTheta = (dotProduct_AngleBetweenTheTwoLinesClockwise(AB, BC) / (AB_length * BC_length));
    // 计算夹角的度数
    double angle = std::acos(cosTheta) * 180 / M_PI;
    // 根据叉积的符号调整角度
    if (cross < 0) {
        // 如果叉积  > 0, AC在AB的逆时针方向； = 0, AB和AC共线； < 0, AC在AB的顺时针方向
    }
    else {
        // 如果叉积为负，BC在AB的逆时针方向，所以需要从360度中减去角度
        angle = 360 - angle;
    }
    // 确保角度在0-360度之间
    if (angle < 0) {
        angle += 360;
    }
    return angle;
}
// int main() {
//     point_t A = { 0, 0 };
//     point_t B = { 4, 0 };
//     point_t C = { 4, 4 };

//     double angle = AngleBetweenTheTwoLinesClockwise(A, B, C);
//     std::cout << "The angle between AB and BC is: " << angle << " degrees" << std::endl;

//     getchar();
//     return 0;
// }



//// 计算线段AB绕B点逆时针旋转到BC线段的角度
// 辅助函数：计算两个向量的叉积，对于2D向量，叉积的z分量可以用来确定向量之间的旋转方向
double crossProduct_AngleBetweenTheTwoLinesCounterclockwise(const point_t& a, const point_t& b)
{
    return a.x * b.y - a.y * b.x;
}
// 辅助函数，计算两个向量的点积
double dotProduct_AngleBetweenTheTwoLinesCounterclockwise(const point_t& a, const point_t& b)
{
    return a.x * b.x + a.y * b.y;
}
double CalculateLineAndPoint::AngleBetweenTheTwoLinesCounterclockwise (const point_t& A, const point_t& B, const point_t& C)
{
    // 计算向量AB和BC
    point_t AB = { A.x - B.x, A.y - B.y };
    point_t BC = { C.x - B.x, C.y - B.y };

    // 计算叉积的z分量，如果叉积为正，则BC在AB的顺时针方向
    double cross = crossProduct_AngleBetweenTheTwoLinesClockwise(AB, BC);

    // 计算向量AB和BC的长度
    double AB_length = std::sqrt(std::abs( AB.x * AB.x + AB.y * AB.y) );
    double BC_length = std::sqrt(std::abs( BC.x * BC.x + BC.y * BC.y) );

    // 确保AB和BC不都是零向量
    if (AB_length == 0 || BC_length == 0) {
        return 0; // 如果其中一个向量是零向量，那么无法定义旋转角度
    }

    // 计算夹角的余弦值
    double cosTheta = (dotProduct_AngleBetweenTheTwoLinesClockwise(AB, BC) / (AB_length * BC_length));

    // 计算夹角的度数
    double angle = std::acos(cosTheta) * 180 / M_PI;

    // 根据叉积的符号调整角度
    if (cross < 0)
    {
        // 如果叉积  > 0, AC在AB的逆时针方向； = 0, AB和AC共线； < 0, AC在AB的顺时针方向
        angle = 360 - angle;
    }

    // 确保角度在0-360度之间
    if (angle < 0)
    {
        angle += 360;
    }

    return angle;
}
// int main() {
//     point_t A = { 0, 0 };
//     point_t B = { 4, 0 };
//     point_t C = { 4, 4 };

//     double angle = AngleBetweenTheTwoLinesClockwise(A, B, C);
//     std::cout << "The angle between AB and BC is: " << angle << " degrees" << std::endl;

//     getchar();
//     return 0;
// }







//// 计算线段AB绕B点你是正或者顺时针旋转到BC的角度
double CalculateLineAndPoint::
AngleBetweenTheTwoLinesClockwiseOrCounterclock( const point_t& A, const point_t& B, const point_t& C, const std::string & RotateDirection )
{
    // 最后返回的结果值
    double Result;


    //// 如果是逆时针方向旋转
    if( RotateDirection == "Counterclockwise" )
    {
        Result = AngleBetweenTheTwoLinesCounterclockwise ( A, B, C);
    }
    //// 如果是顺时针方向旋转
    else if( RotateDirection == "Clockwise" )
    {
        Result = AngleBetweenTheTwoLinesClockwise ( A, B, C);
    }
    else std::cout << "Error g8s5d7f8gasg" << std::endl;
    
    return Result;
}










//// 计算最左、最右、最上、最下四个点
std::vector<std::pair<double, double>> CalculateLineAndPoint::
findExtremePoints(const std::vector<std::pair<double, double>>& vec_Point)
{
    std::vector<std::pair<double, double>> extremePoints(4);

    // 初始化四个极值点为空点
    extremePoints[0] = std::make_pair(-(std::numeric_limits<double>::max)(), 0); // 横坐标最大点
    extremePoints[1] = std::make_pair((std::numeric_limits<double>::max)(), 0); // 横坐标最小点
    extremePoints[2] = std::make_pair(0, -(std::numeric_limits<double>::max)()); // 纵坐标最大点
    extremePoints[3] = std::make_pair(0, (std::numeric_limits<double>::max)()); // 纵坐标最小点

    // 遍历所有点
    for (const auto& point : vec_Point) {
        // 更新横坐标最大和最小的点
        if (point.first > extremePoints[0].first) extremePoints[0] = point;
        if (point.first < extremePoints[1].first) extremePoints[1] = point;

        // 更新纵坐标最大和最小的点
        if (point.second > extremePoints[2].second) extremePoints[2] = point;
        if (point.second < extremePoints[3].second) extremePoints[3] = point;
    }

    return extremePoints;
}
std::vector<std::pair<double, double>> CalculateLineAndPoint::findExtremePoints( const std::vector<std::pair<point_t, point_t>>& vec_linePoint ) 
{
    std::vector<std::pair<double, double>> extremePoints;

    // 初始化极端值
    double minX = (std::numeric_limits<double>::max)();
    double maxX = std::numeric_limits<double>::lowest();
    double minY = (std::numeric_limits<double>::max)();
    double maxY = std::numeric_limits<double>::lowest();

    // 遍历输入向量，更新极端值
    for (const auto& linePoint : vec_linePoint)
    {
        const point_t& p1 = linePoint.first;
        const point_t& p2 = linePoint.second;

        minX = std::min(minX, std::min(p1.x, p2.x));
        maxX = std::max(maxX, std::max(p1.x, p2.x));
        minY = std::min(minY, std::min(p1.y, p2.y));
        maxY = std::max(maxY, std::max(p1.y, p2.y));
    }
    // 将极端值存入输出向量
    extremePoints.push_back(std::make_pair(minX, maxY));
    extremePoints.push_back(std::make_pair(maxX, minY));
    extremePoints.push_back(std::make_pair(maxX, maxY));
    extremePoints.push_back(std::make_pair(minX, minY));
    
    return extremePoints;
}
std::vector<std::pair<double, double>> CalculateLineAndPoint::findExtremePoints(const std::vector< std::tuple< point_t, point_t, std::string > > & vec_DXF_Line) 
{
    std::vector<std::pair<double, double>> extremePoints;

    // 初始化极端值
    double minX = (std::numeric_limits<double>::max)();
    double maxX = std::numeric_limits<double>::lowest();
    double minY = (std::numeric_limits<double>::max)();
    double maxY = std::numeric_limits<double>::lowest();

    // 遍历输入向量，更新极端值
    for (const auto& linePoint : vec_DXF_Line) {
        const point_t& p1 = std::get<0>(linePoint);
        const point_t& p2 = std::get<1>(linePoint);

        minX = std::min(minX, std::min(p1.x, p2.x));
        maxX = std::max(maxX, std::max(p1.x, p2.x));
        minY = std::min(minY, std::min(p1.y, p2.y));
        maxY = std::max(maxY, std::max(p1.y, p2.y));
    }
    // 将极端值存入输出向量
    extremePoints.push_back(std::make_pair(minX, maxY));
    extremePoints.push_back(std::make_pair(maxX, minY));
    extremePoints.push_back(std::make_pair(maxX, maxY));
    extremePoints.push_back(std::make_pair(minX, minY));
    
    return extremePoints;
}




//// 删除容器中  起始点和终止点 重合的元素
void CalculateLineAndPoint::RemoveEqualStartEndPoints(std::vector<std::tuple<point_t, point_t, std::string>>& vec_Line) {
    // 创建一个新的 vector，用于存储不重复的元素
    std::vector<std::tuple<point_t, point_t, std::string>> uniqueLines;

    // 遍历 vec_Line 中的每个元素
    for (const auto& line : vec_Line) {
        // 获取当前元素中的两个点
        point_t start = std::get<0>(line);
        point_t end = std::get<1>(line);

        // 检查起始点和终止点的坐标是否相同
        if (start.x != end.x || start.y != end.y) {
            // 如果不相同，则将当前元素添加到 uniqueLines 中
            uniqueLines.push_back(line);
        }
    }

    // 将 uniqueLines 中的元素复制回 vec_Line
    vec_Line = uniqueLines;
}

// int main() {
//     // 示例数据
//     std::vector<std::tuple<point_t, point_t, std::string>> vec_Line = {
//         {{1.0, 2.0}, {3.0, 4.0}, "Line1"},
//         {{2.0, 3.0}, {2.0, 3.0}, "Line2"}, // 该元素将被删除
//         {{4.0, 5.0}, {6.0, 7.0}, "Line3"}
//     };

//     // 调用函数删除重复线条
//     removeDuplicateLines(vec_Line);

//     // 打印结果
//     for (const auto& line : vec_Line) {
//         std::cout << std::get<2>(line) << std::endl;
//     }
//     getchar();
//     return 0;
// }




////  删除容器中的重合线条
// 计算两个点是否相同
bool pointsEqual_removeIntersectingLines(const point_t& p1, const point_t& p2) {
    return p1.x == p2.x && p1.y == p2.y;
}
// 检查两个线段是否相交
bool linesIntersect_removeIntersectingLines(const std::tuple<point_t, point_t, std::string>& line1,
    const std::tuple<point_t, point_t, std::string>& line2) {
    point_t start1 = std::get<0>(line1);
    point_t end1 = std::get<1>(line1);
    point_t start2 = std::get<0>(line2);
    point_t end2 = std::get<1>(line2);

    return (pointsEqual_removeIntersectingLines(start1, start2) && pointsEqual_removeIntersectingLines(end1, end2)) ||
        (pointsEqual_removeIntersectingLines(start1, end2) && pointsEqual_removeIntersectingLines(end1, start2));
}
// 主函数
void CalculateLineAndPoint::removeIntersectingLines(std::vector<std::tuple<point_t, point_t, std::string>>& vec_Line) {
    std::vector<std::tuple<point_t, point_t, std::string>> uniqueLines;

    // 遍历 vec_Line 中的每个元素
    for (size_t i = 0; i < vec_Line.size(); ++i) {
        bool intersecting = false;
        // 检查当前线段与之前的线段是否相交
        for (size_t j = 0; j < i; ++j) {
            if (linesIntersect_removeIntersectingLines(vec_Line[i], vec_Line[j])) {
                intersecting = true;
                break;
            }
        }

        if (!intersecting) {
            uniqueLines.push_back(vec_Line[i]);
        }
    }
    // 将 uniqueLines 中的元素复制回 vec_Line
    vec_Line = uniqueLines;
}
// int main() {
//     // 示例数据
//     std::vector<std::tuple<point_t, point_t, std::string>> vec_Line = {
//         {{1.0, 2.0}, {3.0, 4.0}, "Line1"},
//         {{2.0, 3.0}, {4.0, 5.0}, "Line2"},
//         {{3.0, 4.0}, {5.0, 6.0}, "Line3"},
//         {{4.0, 5.0}, {6.0, 7.0}, "Line4"},
//         {{5.0, 6.0}, {3.0, 4.0}, "Line5"}, // 该元素将被删除
//         {{6.0, 7.0}, {8.0, 9.0}, "Line6"},
//         {{1.0, 2.0}, {3.0, 4.0}, "Line7" }
//     };

//     // 调用函数删除相交线条
//     removeIntersectingLines(vec_Line);

//     // 打印结果
//     for (const auto& line : vec_Line) {
//         std::cout << std::get<2>(line) << std::endl;
//     }

//     getchar();
//     return 0;
// }




//// 将万能展开、剖面展开容器里面的点向向右进行平移"PreviousCaseExtremeBottom"个单位
void CalculateLineAndPoint::Translate_UniversalResult( std::vector<std::tuple<point_t, point_t, std::string>> & vec_CurrentDxfResultLine,
                                                        std::vector< std::tuple< point_t, double, std::string > > & vec_CurrentDxfResultCircle,
                                                        double PreviousCaseExtremeBottom 
                                                    ) 
{
    // 偏移线条
    if( vec_CurrentDxfResultLine.size() > 0 )
    {
        for ( auto& point_tuple : vec_CurrentDxfResultLine)
        {
            std::get<0>(point_tuple).x = std::get<0>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
            std::get<1>(point_tuple).x = std::get<1>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
        }
    }

    // 偏移圆形角码孔
    if( vec_CurrentDxfResultCircle.size() > 0 )
    {
        for ( auto& point_tuple : vec_CurrentDxfResultCircle)
        {
            std::get<0>(point_tuple).x = std::get<0>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
        }
    }
}








//// 将圆弧展开容器里面的点向向下进行平移，平移距离是上一个工况得最底层点得Y值-3000mm
void CalculateLineAndPoint::Translate_ArcResult( std::vector<std::tuple<point_t, point_t, std::string>> & vec_CurrentDxfResultLine,
                                                    std::vector< std::tuple< point_t, double, double, double, std::string > > & vec_CurrentDxfResultArc,
                                                    std::vector<std::tuple<point_t, double, std::string>> & vec_CurrentDxfResultCircle,
                                                    double PreviousCaseExtremeBottom 
                                            )
{
    // 偏移线条
    if( vec_CurrentDxfResultLine.size() > 0 )
    {
        for ( auto& point_tuple : vec_CurrentDxfResultLine)
        {
            std::get<0>(point_tuple).x = std::get<0>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
            std::get<1>(point_tuple).x = std::get<1>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
        }
    }

    // 偏移圆弧
    if( vec_CurrentDxfResultArc.size() > 0 )
    {
        for ( auto& point_tuple : vec_CurrentDxfResultArc)
        {
            std::get<0>(point_tuple).x = std::get<0>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
        }
    }

    // 偏移圆
    if( vec_CurrentDxfResultCircle.size() > 0 )
    {
        for ( auto& point_tuple : vec_CurrentDxfResultCircle)
        {
            std::get<0>(point_tuple).x = std::get<0>(point_tuple).x + std::abs(PreviousCaseExtremeBottom);
        }
    }
}








//// 计算两条线段的交点，当y值为1.23456，则两条线平行，点的x值是两条线的距离
point_t CalculateLineAndPoint::TwoLineIntersectionOrDistance(const std::pair<point_t, point_t>& Line_First, const std::pair<point_t, point_t>& Line_Second) 
{
    double x1 = Line_First.first.x;
    double y1 = Line_First.first.y;
    double x2 = Line_First.second.x;
    double y2 = Line_First.second.y;

    double x3 = Line_Second.first.x;
    double y3 = Line_Second.first.y;
    double x4 = Line_Second.second.x;
    double y4 = Line_Second.second.y;

    double denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);

    // 如果两条线段平行
    if (denominator <= 0.01 && denominator >= -0.01) 
    {
        double Distance;

        if (Line_First.first.x != Line_First.second.x && Line_First.first.y != Line_First.second.y)
        {
            // 计算直线斜率
            double Line_K = (Line_First.first.y - Line_First.second.y) / (Line_First.first.x - Line_First.second.x);
            // 直线方程：y - y1 = Line_K(x - x1)，其中(x1, y1)为已知点
            // 垂直距离公式：Distance = |Line_K * x3 - y3 + y1 - Line_K * x1| / sqrt(Line_K^2 + 1)
            Distance = std::abs(Line_K * Line_Second.first.x - Line_Second.first.y + Line_First.first.y - Line_K * Line_First.first.x) / std::sqrt(std::abs(Line_K * Line_K + 1));
        }
        else if (Line_First.first.x == Line_First.second.x && Line_First.first.y != Line_First.second.y)
        {
            Distance = std::abs(Line_First.first.x - Line_Second.first.x);
        }
        else if (Line_First.first.x != Line_First.second.x && Line_First.first.y == Line_First.second.y)
        {
            Distance = std::abs(Line_First.first.y - Line_Second.first.y);
        }
        return { Distance, 1.23456 };  //这个地方要做个检测，如果输出点的y值是 1.23456 ，则两条线是平行的
    }

    double intersect_x = ((x1 * y2 - y1 * x2) * (x3 - x4) - (x1 - x2) * (x3 * y4 - y3 * x4)) / denominator;
    double intersect_y = ((x1 * y2 - y1 * x2) * (y3 - y4) - (y1 - y2) * (x3 * y4 - y3 * x4)) / denominator;

    return { intersect_x, intersect_y };
}
// int main() {
//     // 测试
//     std::pair<point_t, point_t> Line_First = { {1, 1}, {4, 5} };
//     std::pair<point_t, point_t> Line_Second = { {2, 2}, {5, 6} };

//     point_t result = TwoLineIntersectionOrDistance(Line_First, Line_Second);

//     std::cout << "Intersection or Distance: (" << result.x << ", " << result.y << ")" << std::endl;

//     getchar();
//     return 0;
// }



//// 计算一条线段的K值，但是返回值是个 string，为了适应k值不存的情况
std::string  CalculateLineAndPoint::CalaculateLine_K( const point_t& StartPoint, const point_t& EndPoint )
{
    // 计算斜率
    double dx = EndPoint.x - StartPoint.x;
    double dy = EndPoint.y - StartPoint.y;
    // 线条垂直
    if (dx == 0) 
    {
        return "Vertical";
    }
    // 线条水平
    else if( dy == 0 )
    {
        return "Horizontal";
    }
    // 线条为斜线
    else 
    {
        return std::to_string(dy / dx);
    }
}
std::string  CalculateLineAndPoint::CalaculateVerticalLine_K( const point_t& StartPoint, const point_t& EndPoint )
{
    // 计算斜率
    double dx = EndPoint.x - StartPoint.x;
    double dy = EndPoint.y - StartPoint.y;
    // 线条垂直，与其垂直的是水平
    if (dx == 0) 
    {
        return "Horizontal";
    }
    // 线条水平，与其垂直的是垂直
    else if( dy == 0 )
    {
        return "Vertical";
    }
    // 线条为斜线
    else 
    {
        return std::to_string(-1*dy / dx) ;
    }
}






//// 输入线条K值和线条上的一个点，计算垂直于线条距离参考点1 distance 的两个解，按照 参考点2、参考点1线条 绕 参考点2转动，选择出是顺时针的解还是逆时针的解
point_t CalculateLineAndPoint :: SolutionsForFixedDistancesOfReferencePoints(const std::string & LineK, const point_t & ReferencePoint_1, const double & distance, const point_t ReferencePoint_2, const std::string & Direction)
{
    point_t Point_1;
    point_t Point_2;

    // 如果线条是斜线，则开始计算
    if (LineK != "Vertical" && LineK != "Horizontal")
    {
        // 计算距离
        double Line_K = -1 * std::stod(LineK);
        double d_y = distance * std::sqrt(std::abs( 1 / (1 + std::pow(Line_K, 2) ) ) ); //正值
        double d_x = Line_K * d_y; //正值

        // 计算两个点的坐标
        Point_1 = { ReferencePoint_1.x + d_x, ReferencePoint_1.y + d_y };
        Point_2 = { ReferencePoint_1.x - d_x, ReferencePoint_1.y - d_y };
    }
    // 如果原始线是竖直线，就是和参考点水平的两个点罢了
    else if (LineK == "Vertical")
    {
        Point_1 = { ReferencePoint_1.x + distance, ReferencePoint_1.y };
        Point_2 = { ReferencePoint_1.x - distance, ReferencePoint_1.y };
    }
    // 如果原始线条是水平线，就是和参考点竖直的两个点罢了
    else if (LineK == "Horizontal")
    {
        Point_1 = { ReferencePoint_1.x, ReferencePoint_1.y + distance };
        Point_2 = { ReferencePoint_1.x, ReferencePoint_1.y - distance };
    }

    // 计算 终止点到参考点、终止点到Point_1/Point_2的顺时针旋转角度
    point_t CounterclockwisePoint;
    point_t ClockwisePoint;
    double AngleBetweenReferencePointAndPoint_1 = AngleBetweenTheTwoLinesClockwise(ReferencePoint_1, ReferencePoint_2, Point_1);
    if (AngleBetweenReferencePointAndPoint_1 <= 90)
    {
        ClockwisePoint = Point_1;
        CounterclockwisePoint = Point_2;
    }
    else
    {
        ClockwisePoint = Point_2;
        CounterclockwisePoint = Point_1;
    }
    // 开始指定方向，返回顺时针或者逆时针的值
    if (Direction == "Counterclockwise")
    {
        return CounterclockwisePoint;
    }
    else if (Direction == "Clockwise")
    {
        return ClockwisePoint;
    }
    else
    {
        std::cout << "Error " << Direction << std::endl;
        return {0, 0};
    }
}
// int main() 
// {
//     std::string Line_K = "-1"; 
//     point_t ReferencePoint = { -0.5, 0.5 }; 
//     point_t LineEndPoint = { 0, 0 };
//     double distance = 0.707;
//     std::string Direction = "Clockwise";
//     // 计算并输出结果
//     auto pointsOnLine = SolutionsForFixedDistancesOfReferencePoints(Line_K, ReferencePoint, distance, LineEndPoint, Direction);
//     std::cout << "Point on Line L 1: (" << pointsOnLine.x << ", " << pointsOnLine.y << ")\n";

//     getchar();
//     return 0;
// }



//// 某个点逆时针绕原点转动某个角度后的新的点
void CalculateLineAndPoint::
rotatePoint( point_t& PointData, const double & Angle ) 
{
    // 将角度从度转换为弧度
    double Angle_radian = Angle * M_PI / 180.0;

    // 计算旋转后的点坐标
    double newX = PointData.x * cos(Angle_radian) - PointData.y * sin(Angle_radian);
    double newY = PointData.x * sin(Angle_radian) + PointData.y * cos(Angle_radian);
    // 防止出现极小值耽误计算
    if (newX <= 0.001 && newX >= -0.001) newX = 0;
    if (newY <= 0.001 && newY >= -0.001) newY = 0;

    PointData.x = newX;
    PointData.y = newY;
}



//// 一个点绕另一个点逆时针旋转一定角度之后变为新得点
void CalculateLineAndPoint::
RotatePoint(point_t & NeedMovePoint, const point_t & ReferencePoint, const double & Angle)
{
    // 将需要旋转的点转换为相对于旋转中心的坐标
    point_t RelativePoint = { NeedMovePoint.x - ReferencePoint.x, NeedMovePoint.y - ReferencePoint.y };

    // 将角度从度转换为弧度
    double Angle_radian = Angle * M_PI / 180.0;

    // 计算旋转后的坐标
    NeedMovePoint.x = ReferencePoint.x + cos(Angle_radian) * RelativePoint.x - sin(Angle_radian) * RelativePoint.y;
    NeedMovePoint.y = ReferencePoint.y + sin(Angle_radian) * RelativePoint.x + cos(Angle_radian) * RelativePoint.y;
}



//// 检查点 ReferencePoint 是否在线段 Line 上；如果在，则返回1，如果不在则返回0
bool CalculateLineAndPoint::
IsPointOnLineSegment(const point_t& LineStartPoint, const point_t& LineEndPoint, const point_t& ReferencePoint)
{
    double x1 = LineStartPoint.x, y1 = LineStartPoint.y;
    double x2 = LineEndPoint.x, y2 = LineEndPoint.y;
    double x3 = ReferencePoint.x, y3 = ReferencePoint.y;

    // 计算叉积
    double crossProduct = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);

    // 如果叉积为0，则三点共线
    if ( std::abs( crossProduct ) <= 0.00001) return 1;
    else return 0;
}



//// 让容器内的点朝 x 或者 y 正方向方向整体移动
void CalculateLineAndPoint::
MovePointInVectorPositiveDirection( std::vector< std::pair< point_t, point_t > > & vec_Point, std::string Direction, double Distance )
{
    if (Direction == "x")
    {
        for (auto& element : vec_Point)
        {
            element.first.x = element.first.x + Distance;
            element.second.x = element.second.x + Distance;
        }
    }
    else if (Direction == "y")
    {
        for (auto& element : vec_Point)
        {
            element.first.y = element.first.y + Distance;
            element.second.y = element.second.y + Distance;
        }
    }
}
//// 让容器内的点朝 x 或者 y 方向负方向整体移动
void CalculateLineAndPoint::
MovePointInVector(std::vector< std::pair< point_t, point_t > >& vec_Point, std::string Direction, double Distance)
{
    if (Direction == "x")
    {
        for (auto& element : vec_Point)
        {
            element.first.x = element.first.x - Distance;
            element.second.x = element.second.x - Distance;
        }
    }
    else if (Direction == "y")
    {
        for (auto& element : vec_Point)
        {
            element.first.y = element.first.y - Distance;
            element.second.y = element.second.y - Distance;
        }
    }
}



//// 给三个点，前两个点连成线，计算这条线与第三个点之间的垂直距离
double CalculateLineAndPoint::DistanceBetweenPointAndLine( const point_t& firstPoint, const point_t& secondPoint, const point_t& thirdPoint )
{
    double Distance;

    if ( firstPoint.x != secondPoint.x && firstPoint.y != secondPoint.y )
    {
        // 计算直线斜率
        double Line_K = (firstPoint.y - secondPoint.y) / (firstPoint.x - secondPoint.x);
        // 直线方程：y - y1 = Line_K(x - x1)，其中(x1, y1)为已知点
        // 垂直距离公式：Distance = |Line_K * x3 - y3 + y1 - Line_K * x1| / sqrt(Line_K^2 + 1)
        Distance = std::abs(Line_K * thirdPoint.x - thirdPoint.y + firstPoint.y - Line_K * firstPoint.x) / std::sqrt(std::abs( Line_K * Line_K + 1 ) );
    }
    else if (firstPoint.x == secondPoint.x && firstPoint.y != secondPoint.y)
    {
        Distance = std::abs(firstPoint.x - thirdPoint.x);
    }
    else if (firstPoint.x != secondPoint.x && firstPoint.y == secondPoint.y)
    {
        Distance = std::abs(firstPoint.y - thirdPoint.y);
    }
    
    return Distance;
}
// int main()
// {
//     // 示例点
//     point_t FirstPoint = { -1, 0 };
//     point_t SecondPoint = { 0, -1 };
//     point_t ThirdPoint = { 0, 0 };
//     double Distance = DistanceBetweenPointAndLine(FirstPoint, SecondPoint, ThirdPoint);
//     std::cout << "距离是: " << Distance << std::endl;

//     getchar();
//     return 0;
// }




// 计算点到直线的垂直投影点
point_t projectPoint_MoveLineToReferencePoint(const point_t& point, const std::pair<point_t, point_t>& line) 
{
    double dx = line.second.x - line.first.x;
    double dy = line.second.y - line.first.y;
    double length_squared = dx * dx + dy * dy;
    double t = ((point.x - line.first.x) * dx + (point.y - line.first.y) * dy) / length_squared;

    return { line.first.x + t * dx, line.first.y + t * dy };
}
// 向靠近参考点的方向移动线段，返回移动之后的点坐标
std::pair<point_t, point_t> CalculateLineAndPoint::MoveLineToReferencePoint(const std::pair<point_t, point_t>& line, const point_t& ReferencePoint, double Distance) 
{
    // 计算线段的方向向量
    double dx = line.second.x - line.first.x;
    double dy = line.second.y - line.first.y;

    // 计算点到线段的垂直投影点
    point_t projected_point = projectPoint_MoveLineToReferencePoint(ReferencePoint, line);

    // 计算移动方向向量
    double ReferencePointToShadowPointLength = std::sqrt(std::abs( (projected_point.x - ReferencePoint.x) * (projected_point.x - ReferencePoint.x) + (projected_point.y - ReferencePoint.y) * (projected_point.y - ReferencePoint.y) ) );
    double move_dx = (ReferencePoint.x - projected_point.x) / ReferencePointToShadowPointLength;
    double move_dy = (ReferencePoint.y - projected_point.y) / ReferencePointToShadowPointLength;

    // 计算移动后的新端点坐标
    point_t new_p1, new_p2;
    new_p1.x = line.first.x + move_dx * Distance;
    new_p1.y = line.first.y + move_dy * Distance;
    new_p2.x = line.second.x + move_dx * Distance;
    new_p2.y = line.second.y + move_dy * Distance;

    return std::make_pair(new_p1, new_p2);
}
// // 测试
// int main() {
//     // 存放需要移动的点
//     std::vector<std::pair<point_t, point_t>> vec_NeedMovePoint = {
//         {{-1, 0}, {-1, 1}},
//         { {0, 1}, {1, 0} }
//     };
//     // 存放参考点
//     std::vector< point_t > vec_ReferencePoint = {
//         {1, 1}, {0, 0}
//     };
//     // 存放移动后的点
//     std::vector<std::pair<point_t, point_t>> vec_ResultPoint;
//     // 移动的距离
//     double Distance = 2;

//     //循环 vec_NeedMovePoint 容器
//     for (size_t order0 = 0; order0 <= vec_NeedMovePoint.size() - 1; ++order0)
//     {
//         const auto& element_NeedMovePoint = vec_NeedMovePoint[order0];
//         const auto& element_ReferencePoint = vec_ReferencePoint[order0];
//         std::pair<point_t, point_t> moved_lines = MoveLineToReferencePoint(element_NeedMovePoint, element_ReferencePoint, Distance);

//         vec_ResultPoint.push_back(moved_lines);
//     }
//     // 输出移动后的线段
//     for (const auto& line : vec_ResultPoint) {
//         std::cout << "(" << line.first.x << ", " << line.first.y << ") - (" << line.second.x << ", " << line.second.y << ")\n";
//     }
//     getchar();
//     return 0;
// }



//// 颠倒容器内的数据，让第一个变成最后一个，让最后一个变成第一个
void CalculateLineAndPoint::ReverseDataInVector ( std::vector< std::pair< point_t, point_t> >& vec_Polyline_Point )
{
    vec_Polyline_Point.resize(vec_Polyline_Point.size()); // 重新分配空间，避免复制
    // std::reverse 用来反转
    std::reverse(vec_Polyline_Point.begin(), vec_Polyline_Point.end()); 

    // 遍历向量，交换每个pair内的元素
    for (auto& pair : vec_Polyline_Point) {
        std::swap(pair.first, pair.second);
    }
}
// int main() {
//     // 测试数据
//     std::vector<std::pair<point_t, point_t>> vec_Point = {
//         { {1149.4086, 479.2728}, {1149.4086, 459.2728} },
//         { {1149.4086, 459.2728}, {549.4086, 459.2728} },
//         { {549.4086, 459.2728}, {652.9362, 845.6431} },
//         { {652.9362, 845.6431}, {672.2547, 840.4667} },
//     };
//     // 调用函数
//     reverseVectorAndPairs(vec_Point);

//     // 打印结果
//     for (const auto& pair : vec_Point) {
//         std::cout << "(" << pair.second.x << ", " << pair.second.y << "), ("
//             << pair.first.x << ", " << pair.first.y << ")" << std::endl;
//     }

//     getchar();
//     return 0;
// }




//// 计算从线段起始点或者终止点开始距离 Distance 的点的坐标，Distance 要小于线段的长度
point_t CalculateLineAndPoint::ResultOfFixedDistanceOnlineFromStartOrEnd(point_t StartPoint, point_t EndPoint, double Distance, std::string Kind)
{
    // 计算向量
    point_t vector;
    vector.x = EndPoint.x - StartPoint.x;
    vector.y = EndPoint.y - StartPoint.y;

    // 计算向量的长度，即线段的长度
    double segmentLength = sqrt(vector.x * vector.x + vector.y * vector.y);

    // 计算缩放的系数
    double factor = Distance / segmentLength;

    // 根据系数计算结果点
    point_t Result;
    if (Kind == "StartPoint")
    {
        Result.x = StartPoint.x + factor * vector.x;
        Result.y = StartPoint.y + factor * vector.y;
    }
    else if(Kind == "EndPoint")
    {
        Result.x = EndPoint.x - factor * vector.x;
        Result.y = EndPoint.y - factor * vector.y;
    }
    else std::cout << "Error " << Kind << std::endl;

    return Result;
}





//// 计算从线段起始点或者终止点开始距离 Distance 的点的坐标，点不在线段内，只是在线段的延长线上
point_t CalculateLineAndPoint::ResultOfFixedDistanceOnlineFromStartOrEndButNotInLine(point_t StartPoint, point_t EndPoint, double Distance, std::string Kind)
{
    // 计算向量
    point_t vector;
    vector.x = EndPoint.x - StartPoint.x;
    vector.y = EndPoint.y - StartPoint.y;

    // 计算向量的长度，即线段的长度
    double segmentLength = sqrt(vector.x * vector.x + vector.y * vector.y);

    // 计算缩放的系数
    double factor = Distance / segmentLength;

    // 根据系数计算结果点
    point_t Result;
    if (Kind == "StartPoint")
    {
        Result.x = StartPoint.x - factor * vector.x;
        Result.y = StartPoint.y - factor * vector.y;
    }
    else if (Kind == "EndPoint")
    {
        Result.x = EndPoint.x + factor * vector.x;
        Result.y = EndPoint.y + factor * vector.y;
    }

    return Result;
}




//// 计算一个容器的子容器内所有的线条，找到垂直于X轴最左边和最右边的线条，然后将数据存储到容器中
std::vector<std::pair<std::pair<point_t, point_t>, std::pair<point_t, point_t>>> CalculateLineAndPoint::
        FindExtremeLineVerticalXAxis(const std::vector<std::vector<std::pair<point_t, point_t>>>& InputVector)
{
    std::vector<std::pair<std::pair<point_t, point_t>, std::pair<point_t, point_t>>> Result;


    for( int Order0 = 0; Order0 <= InputVector.size() - 1; ++Order0  )
    {
        const auto & Element0_0 = InputVector[Order0];

        std::pair<point_t, point_t> LeftLine = { { (std::numeric_limits<double>::max)(), (std::numeric_limits<double>::max)() }, {(std::numeric_limits<double>::max)(), (std::numeric_limits<double>::max)()} };
        std::pair<point_t, point_t> RightLine = { {std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()}, { std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest() } };

        for (int Order1 = 0; Order1 <= Element0_0.size() - 1; ++Order1 )
        {
            const auto & Element1_0 = Element0_0[Order1];

            // 假设垂直于X轴的线段x坐标相同
            if (Element1_0.first.x <= Element1_0.second.x + 0.1 && Element1_0.first.x >= Element1_0.second.x - 0.1)
            {
                if ( Element1_0.first.x < LeftLine.first.x) LeftLine = Element1_0;

                if ( Element1_0.first.x > RightLine.first.x) RightLine = Element1_0;
            }
        }

        // 如果找到了线段，添加到结果中
        Result.push_back({LeftLine, RightLine});
    }

    return Result;
}





// 输入一个线条容器、序号"Index"、线条长度"NewLineLength"
std::vector< std::pair<point_t, point_t> > CalculateLineAndPoint::FalseSizeToTrueSize( const std::vector< std::pair<point_t, point_t> > & vec_Line, const int & Index, const double & NewLineLength)
{
    // 最后返回的容器
    std::vector< std::pair<point_t, point_t> > Result = vec_Line;

    // 取出当前序号的线条起始点和终止点
    auto & StartPoint = Result[Index].first;
    auto & EndPoint = Result[Index].second;

    // 当前线段长度，之后会计算方向
    double IndexLineLength = std::sqrt( (StartPoint.x - EndPoint.x)* (StartPoint.x - EndPoint.x) + (StartPoint.y - EndPoint.y)* (StartPoint.y - EndPoint.y));

    // 这条线段之后点的移动方向
    std::string MoveDirection;
    // 这条线段之后的点的移动距离
    double MoveDistance = NewLineLength - IndexLineLength;

    //// 如果线条是竖直的
    if (std::abs(StartPoint.x - EndPoint.x) <= 0.001)
    {
        MoveDirection = "Y_Direction";

        // 对正负进行分类，当前默认的距离是正的
        if(EndPoint.y - StartPoint.y < 0)
        {
            MoveDistance = 0 - MoveDistance;
        } 
    }
    //// 如果线条是水平的
    else if (std::abs(StartPoint.y - EndPoint.y) <= 0.001)
    {
        MoveDirection = "X_Direction";

        // 对正负进行分类，当前默认的距离是正的
        if (EndPoint.x - StartPoint.x < 0)
        {
            MoveDistance = 0 - MoveDistance;
        }
    }
    //// 如果既不垂直也不水平，则直接返回初始容器
    else
    {
        std::cout << "Error dfsjlg798g" << std::endl;
        return Result;
    }

    //// 修改一下Index线条的终止点
    //// 如果是向Y方向移动
    if (MoveDirection == "Y_Direction")
    {
        auto& Element0 = Result[Index];
        Element0.second.y = Element0.second.y + MoveDistance;
    }
    //// 如果是向X正方向移动
    else if (MoveDirection == "X_Direction")
    {
        auto& Element0 = Result[Index];
        Element0.second.x = Element0.second.x + MoveDistance;
    }

    // 从序号的下一条线开始遍历线条对终止点和起始点进行修改
    for ( int Order0 = Index+1; Order0 <= Result.size() - 1; ++Order0 )
    {
        // 取出当前循环中的线条起始点和终止点
        auto & Element0_0 = Result[Order0].first;
        auto & Element0_1 = Result[Order0].second;

        //// 如果是向Y方向移动
        if (MoveDirection == "Y_Direction")
        {
            Element0_0.y = Element0_0.y + MoveDistance;
            Element0_1.y = Element0_1.y + MoveDistance;
        }
        //// 如果是向X方向移动
        else if (MoveDirection == "X_Direction")
        {
            Element0_0.x = Element0_0.x + MoveDistance;
            Element0_1.x = Element0_1.x + MoveDistance;
        }
    }

    return Result;
}






// 函数用于计算给定点围绕由两点定义的直线的对称点
point_t CalculateLineAndPoint::getSymmetricPoint(const point_t& LineStartPoint, const point_t& LineEndPoint, const point_t& NeedSymmetricPoint)
{
    // 向量SymmetricLine
    point_t SymmetricLine = { LineEndPoint.x - LineStartPoint.x, LineEndPoint.y - LineStartPoint.y };
    // 向量LineStartPointAndNeedSymmetricPoint
    point_t LineStartPointAndNeedSymmetricPoint = { NeedSymmetricPoint.x - LineStartPoint.x, NeedSymmetricPoint.y - LineStartPoint.y };

    // SymmetricLine长度
    double SymmetricLineLength = std::sqrt(SymmetricLine.x * SymmetricLine.x + SymmetricLine.y * SymmetricLine.y);

    // LineStartPointAndNeedSymmetricPoint在SymmetricLine上的投影
    double proj = ((LineStartPointAndNeedSymmetricPoint.x * SymmetricLine.x) + (LineStartPointAndNeedSymmetricPoint.y * SymmetricLine.y)) / (SymmetricLineLength * SymmetricLineLength);

    // SymmetricLine上的足点Q
    point_t Q = { LineStartPoint.x + proj * SymmetricLine.x, LineStartPoint.y + proj * SymmetricLine.y };


    // 对称点NeedSymmetricPoint'
    point_t SymmetricPoint = { 2 * Q.x - NeedSymmetricPoint.x, 2 * Q.y - NeedSymmetricPoint.y };

    return SymmetricPoint;
}








// 线与圆的交点计算函数，如果交点不存在，则结果点都设定为{9999, 9999}；如果有一个交点，则第一个点设定为切点，第二个点设定为{9999, 9999}；如果有两个交点，则第一个点设定为x值较小的点，第二个点设定为x值较大的点
std::pair<point_t, point_t> CalculateLineAndPoint::
            lineCircleAllIntersectionPoint(const point_t& StartPoint, const point_t& EndPoint, const point_t& CenterPoint, double Radius)
{
    point_t result[2] = { {9999, 9999}, {9999, 9999} };
    double dx = EndPoint.x - StartPoint.x;
    double dy = EndPoint.y - StartPoint.y;
    double A = dx * dx + dy * dy;
    double B = 2 * (dx * (StartPoint.x - CenterPoint.x) + dy * (StartPoint.y - CenterPoint.y));
    double C = (StartPoint.x - CenterPoint.x) * (StartPoint.x - CenterPoint.x) +
        (StartPoint.y - CenterPoint.y) * (StartPoint.y - CenterPoint.y) -
        pow(Radius, 2);

    // 计算判别式
    double discriminant = B * B - 4 * A * C;

    if (discriminant < 0) {
        // 没有交点
        return { result[0], result[1] };
    }
    else if (discriminant == 0) {
        // 一个交点
        double t = -B / (2 * A);
        result[0].x = StartPoint.x + t * dx;
        result[0].y = StartPoint.y + t * dy;
        return { result[0], result[1] };
    }
    else {
        // 两个交点
        double sqrt_discriminant = sqrt(discriminant);
        double t1 = (-B + sqrt_discriminant) / (2 * A);
        double t2 = (-B - sqrt_discriminant) / (2 * A);
        result[0].x = StartPoint.x + t1 * dx;
        result[0].y = StartPoint.y + t1 * dy;
        result[1].x = StartPoint.x + t2 * dx;
        result[1].y = StartPoint.y + t2 * dy;

        // 根据x坐标排序结果
        if (result[0].x > result[1].x) {
            std::swap(result[0], result[1]);
        }

        return { result[0], result[1] };
    }
}







// 计算线与圆的交点，如果交点不存在，则返回{ 9999, 9999 }；如果交点存在一个，则返回交点；如果交点有俩，则返回距离"ReferencePoint1"距离最近的交点
point_t CalculateLineAndPoint::lineAndCircleIntersection(const point_t& ReferencePoint1, const point_t& ReferencePoint2, const point_t& CenterPoint, double Radius)
{
    point_t result = { 9999, 9999 }; // 初始结果为无效点
    double dx = ReferencePoint2.x - ReferencePoint1.x;
    double dy = ReferencePoint2.y - ReferencePoint1.y;
    double A = dx * dx + dy * dy;
    double B = 2 * (dx * (ReferencePoint1.x - CenterPoint.x) + dy * (ReferencePoint1.y - CenterPoint.y));
    double C = pow(CenterPoint.x - ReferencePoint1.x, 2) + pow(CenterPoint.y - ReferencePoint1.y, 2) - Radius * Radius;

    // 计算判别式
    double discriminant = B * B - 4 * A * C;

    if (discriminant >= 0) {
        // 有一个或两个交点
        double sqrt_discriminant = sqrt(discriminant);
        double t1 = (-B + sqrt_discriminant) / (2 * A);
        double t2 = (-B - sqrt_discriminant) / (2 * A);

        // 计算两个交点
        point_t point1 = { ReferencePoint1.x + t1 * dx, ReferencePoint1.y + t1 * dy };
        point_t point2 = { ReferencePoint1.x + t2 * dx, ReferencePoint1.y + t2 * dy };

        // 选择距离RerencePoint1最近的点作为结果
        double dist1 = (ReferencePoint1.x - point1.x) * (ReferencePoint1.x - point1.x) + (ReferencePoint1.y - point1.y) * (ReferencePoint1.y - point1.y);
        double dist2 = (ReferencePoint1.x - point2.x) * (ReferencePoint1.x - point2.x) + (ReferencePoint1.y - point2.y) * (ReferencePoint1.y - point2.y);
        if (dist1 < dist2) {
            result = point1;
        }
        else {
            result = point2;
        }
    }

    return result;
}









//// 计算多边形组成的线条是顺时针还是逆时针
std::string CalculateLineAndPoint::
PolygonClockwiseOrCounterclockwise(const std::vector<std::pair<point_t, point_t>>& Input)
{
    // 返回的结果值
    std::string Result;

    //// 循环多边形的线条
    double AllArea = 0;
    for ( int Order0_0 = 0; Order0_0 <= Input.size() - 1; ++Order0_0)
    {
        // 取出当前线条
        const auto & [CurrentLineStart, CurrentLineEnd] = Input[Order0_0];

        AllArea = CurrentLineStart.x * CurrentLineEnd.y - CurrentLineStart.y * CurrentLineEnd.x + AllArea;
    }

    if (AllArea > 0) Result = "Counterclockwise";
    else if (AllArea < 0) Result = "Clockwise";
    else std::cout << "Error gf8sd7g" << std::endl;

    return Result;
}









//// 将传入的多边形向内或者向外缩小或者扩大"Resuire"距离
void CalculateLineAndPoint::
EnlargeOrShrinkPolygon( std::vector<std::pair<point_t, point_t>>& InputPloygon, const std::string& ChangeDirection, const double& Resuire)
{
    // 首先计算多边形是顺时针还是逆时针
    std::string DrawPloygonDirection = PolygonClockwiseOrCounterclockwise(InputPloygon);

    // 缓存个多边形出来
    std::vector<std::pair<point_t, point_t>> InputPloygonTemp = InputPloygon;


    //// 如果是顺时针画线，并且是缩小的；或者逆时针画线，并且是扩大的
    if ( (DrawPloygonDirection == "Clockwise" && ChangeDirection == "Inward") || (DrawPloygonDirection == "Counterclockwise" && ChangeDirection == "Outward") )
    {
        //// 遍历多边形
        for (int Order0_0 = 0; Order0_0 <= InputPloygon.size() - 1; ++Order0_0)
        {
            // 取出当前线条
            auto& [ CurrentLineStart, CurrentLineEnd ] = InputPloygon[Order0_0];

            // 当前线条的K值
            std::string CurrentLine_K = CalaculateLine_K(CurrentLineStart, CurrentLineEnd);

            // 求解现在线条的新点
            point_t CurrentLineStartTemp0 = SolutionsForFixedDistancesOfReferencePoints(CurrentLine_K, CurrentLineStart, Resuire, CurrentLineEnd, "Counterclockwise");
            point_t CurrentLineEndTemp0 = SolutionsForFixedDistancesOfReferencePoints(CurrentLine_K, CurrentLineEnd, Resuire, CurrentLineStart, "Clockwise");


            //// 如果是第一条线
            if (Order0_0 == 0)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygonTemp[InputPloygonTemp.size() - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Counterclockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Clockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygonTemp[Order0_0 + 1];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Counterclockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Clockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
            //// 如果是中间的线
            else if (Order0_0 != InputPloygon.size() - 1 && Order0_0 != 0)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygonTemp[Order0_0 - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Counterclockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Clockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygonTemp[Order0_0 + 1];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Counterclockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Clockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
            //// 如果是最后一条线
            else if (Order0_0 == InputPloygon.size() - 1)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygonTemp[Order0_0 - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Counterclockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Clockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygonTemp[0];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Counterclockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Clockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
        }
    }
    //// 如果是顺时针画线，并且是扩大的；或者是逆时针画线，并且是缩小的
    else if ( (DrawPloygonDirection == "Clockwise" && ChangeDirection == "Outward") || (DrawPloygonDirection == "Counterclockwise" && ChangeDirection == "Inward") )
    {
        //// 遍历多边形
        for (int Order0_0 = 0; Order0_0 <= InputPloygon.size() - 1; ++Order0_0)
        {
            // 取出当前线条
            auto& [CurrentLineStart, CurrentLineEnd] = InputPloygon[Order0_0];

            // 当前线条的K值
            std::string CurrentLine_K = CalaculateLine_K(CurrentLineStart, CurrentLineEnd);

            // 求解现在线条的新点
            point_t CurrentLineStartTemp0 = SolutionsForFixedDistancesOfReferencePoints(CurrentLine_K, CurrentLineStart, Resuire, CurrentLineEnd, "Clockwise");
            point_t CurrentLineEndTemp0 = SolutionsForFixedDistancesOfReferencePoints(CurrentLine_K, CurrentLineEnd, Resuire, CurrentLineStart, "Counterclockwise");

            //// 如果是第一条线
            if (Order0_0 == 0)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygon[InputPloygon.size() - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Clockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Counterclockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygon[Order0_0 + 1];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Clockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Counterclockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
            //// 如果是中间的线
            else if (Order0_0 != InputPloygon.size() - 1 && Order0_0 != 0)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygon[Order0_0 - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Clockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Counterclockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygon[Order0_0 + 1];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Clockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Counterclockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
            //// 如果是最后一条线
            else if (Order0_0 == InputPloygon.size() - 1)
            {
                // 取出上一条线
                const auto& [PreviousLineStart, PreviousLineEnd] = InputPloygon[Order0_0 - 1];

                // 当前线条的K值
                std::string PreviousLine_K = CalaculateLine_K(PreviousLineStart, PreviousLineEnd);

                // 求解上一条线条的新点
                point_t PreviousLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineStart, Resuire, PreviousLineEnd, "Clockwise");
                point_t PreviousLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(PreviousLine_K, PreviousLineEnd, Resuire, PreviousLineStart, "Counterclockwise");


                // 取出下一条线
                const auto& [NextLineStart, NextLineEnd] = InputPloygon[0];

                // 当前线条的K值
                std::string NextLine_K = CalaculateLine_K(NextLineStart, NextLineEnd);

                // 求解上一条线条的新点
                point_t NextLineStartTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineStart, Resuire, NextLineEnd, "Clockwise");
                point_t NextLineEndTemp = SolutionsForFixedDistancesOfReferencePoints(NextLine_K, NextLineEnd, Resuire, NextLineStart, "Counterclockwise");

                // 计算交点进行修改
                CurrentLineStart = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { PreviousLineStartTemp, PreviousLineEndTemp });
                CurrentLineEnd = TwoLineIntersectionOrDistance({ CurrentLineStartTemp0, CurrentLineEndTemp0 }, { NextLineStartTemp, NextLineEndTemp });
            }
        }
    }
    else std::cout << "Error 0sd9f88a" << std::endl;
}










//// 计算圆弧的长度
double CalculateLineAndPoint::
CalculateArcLength( const double & ArcRadiu, const double & ArcStartAngle, const double & ArcEndAngle )
{
    double ArcALength = 2 * M_PI * ArcRadiu * ( ArcEndAngle - ArcStartAngle ) / 360;

    return ArcALength;
}









//// 消除容器中线条重合的元素，变成单一的
//// 定义哈希函数
struct DeletRepeatLineIneVector_PointHash 
{
    std::size_t operator()(const point_t& p) const 
    {
        auto hash = std::hash<double>{}(p.x);
        hash ^= std::hash<double>{}(p.y) + 0x9e3779b9 + (hash << 6) + (hash >> 2);
        return hash;
    }
};

//// 用于哈希表的自定义哈希函数
struct DeletRepeatLineIneVector_LineHash 
{
    std::size_t operator()(const std::pair<point_t, point_t>& line) const 
    {
        return DeletRepeatLineIneVector_PointHash{}(line.first) ^ DeletRepeatLineIneVector_PointHash {}(line.second);
    }
};

//// 用于哈希表的自定义相等函数
struct DeletRepeatLineIneVector_LineEqual 
{
    bool operator()(const std::pair<point_t, point_t>& a, const std::pair<point_t, point_t>& b) const 
    {
        return a.first == b.first && a.second == b.second;
    }
};
//// 主函数：消除容器中线条重合的元素，变成单一的
void CalculateLineAndPoint::
DeletRepeatLineIneVector( std::vector< std::tuple< point_t, point_t, std::string > > & InputVector )
{
    std::unordered_map<std::pair<point_t, point_t>, std::string, DeletRepeatLineIneVector_LineHash, DeletRepeatLineIneVector_LineEqual> linesMap;

    for (auto& line : InputVector)
    {
        auto key = std::make_pair(std::get<0>(line), std::get<1>(line));
        if (linesMap.find(key) == linesMap.end()) 
        {
            linesMap[key] = std::get<2>(line);
        }
        else 
        {
            // 如果线条已存在，跳过
            continue;
        }
    }

    // 重建InputVector
    InputVector.clear();
    for (const auto& kv : linesMap) 
    {
        InputVector.push_back(std::make_tuple(kv.first.first, kv.first.second, kv.second));
    }
}










//// 以封闭图形重心点，等比例缩小多边形"ExchangeNumber"倍数
void CalculateLineAndPoint::
ScalePolygon( std::vector<std::pair<point_t, point_t>>& vec_Point, double ExchangeNumber )
{
    // 计算重心
    double centroidX = 0, centroidY = 0;
    int numPoints = vec_Point.size();
    
    for (const auto& point : vec_Point)
    {
        centroidX += (point.first.x + point.second.x) / 2.0;  // 计算每条边的中点
        centroidY += (point.first.y + point.second.y) / 2.0;
    }
    
    centroidX /= numPoints;
    centroidY /= numPoints;

    for (auto& point : vec_Point)
    {
        // 对每个点进行缩放
        point.first.x = centroidX + (point.first.x - centroidX) / ExchangeNumber;
        point.first.y = centroidY + (point.first.y - centroidY) / ExchangeNumber;

        point.second.x = centroidX + (point.second.x - centroidX) / ExchangeNumber;
        point.second.y = centroidY + (point.second.y - centroidY) / ExchangeNumber;
    }
}
//// 以{0,0}点，等比例缩小多边形"ExchangeNumber"倍数
void CalculateLineAndPoint::
ScaleClosedShape(std::vector<std::pair<point_t, point_t>>& vec_Point, double ExchangeNumber)
{
    for (auto& segment : vec_Point) {
        // 缩小起点
        segment.first.x = segment.first.x / ExchangeNumber;
        segment.first.y = segment.first.y / ExchangeNumber;
        // 缩大终点
        segment.second.x = segment.second.x / ExchangeNumber;
        segment.second.y = segment.second.y / ExchangeNumber;
    }
}










//// 将一段圆弧分解为"Number"段直线
std::vector< std::pair< point_t, point_t > > CalculateLineAndPoint::
ResolveArc( const std::tuple<point_t, double, double, double> & Arc, const int & Nmuber )
{
    // 返回的值
    std::vector< std::pair< point_t, point_t > > Result;

    const auto & [ ArcCenter, ArcRadius, ArcStartAngle, ArcEndAngle ] = Arc;

    double SingleAngle = ( std::abs( ArcStartAngle - ArcEndAngle ) ) / Nmuber;

    for( int Order0_0 = 0; Order0_0 <= Nmuber - 1; ++Order0_0 )
    {
        double StartAngle = Order0_0 * SingleAngle + ArcStartAngle;

        double EndAngle = (Order0_0 + 1) * SingleAngle + ArcStartAngle;

        point_t LineStartPoint = { ArcCenter.x + ArcRadius, ArcCenter.y };
        RotatePoint(LineStartPoint, ArcCenter, StartAngle);
        point_t LineEndPoint = { ArcCenter.x + ArcRadius, ArcCenter.y };
        RotatePoint(LineEndPoint, ArcCenter, EndAngle);

        Result.push_back( { LineStartPoint, LineEndPoint } );
    }

    return Result;
}










//// 将3个点转变为圆弧，输入的3个点分别是：圆弧的圆心、圆弧的起始端点、圆弧的终止端点
std::tuple< point_t, double, double, double > CalculateLineAndPoint::
MergeArc( const std::tuple<point_t, point_t, point_t> & ArcData )
{
    // 返回的值
    std::tuple< point_t, double, double, double > Result;

    // 创造弧心
    point_t ArcCentre = std::get<0>(ArcData);

    // 计算半径
    double ArcRadius = calculateSegmentLength( std::get<0>(ArcData), std::get<1>(ArcData) );

    // 计算起始端点角度
    double ArcStartAngle = AngleBetweenTheTwoLinesCounterclockwise( {std::get<0>(ArcData).x + ArcRadius, std::get<0>(ArcData).y}, std::get<0>(ArcData), std::get<1>(ArcData) );

    // 计算终止端点角度
    double ArcEndAngle = AngleBetweenTheTwoLinesCounterclockwise( {std::get<0>(ArcData).x + ArcRadius, std::get<0>(ArcData).y}, std::get<0>(ArcData), std::get<2>(ArcData) );

    Result = { ArcCentre, ArcRadius, ArcStartAngle, ArcEndAngle };

    return Result;
}







#endif
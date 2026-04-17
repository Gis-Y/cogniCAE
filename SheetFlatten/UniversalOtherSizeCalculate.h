#ifndef _OtherSizeCalculate_hxx
#define _OtherSizeCalculate_hxx

//////////////////////////////////////////////////////////////////////////////////////
// put your codes here
#include <iostream>
#include <vector>
#include <utility> // For std::pair
#include <cmath>
#include <string>
#include <map>
#include <list>
#include <fstream>
#include <sstream>
#include <cstdio> // ����printf����

#include <windows.h>

//#include "CalculateLineAndPoint.h"




class OtherSizeCalculate
{
public:
    //// �������۽ǶȰ�����ϵ��
    float PositiveK1(float ThisCaseBendingSize_90, float Angle);
    //// ���㷴�۽ǶȰ�����ϵ��
    float NnegativeK2(float SheetThickness, float Angle, float K1Temp);

    //// �����������ڵ�����ȫ���㼯��ǰ������������
    void MergeVectors( std::vector< std::tuple< point_t, point_t, std::string > >& vec_CurrentDxfResultLine, 
                        std::vector< std::tuple< point_t, double, std::string > > & vec_CurrentDxfResultCircle,
                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_LeftVerticalLine,
                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_RightVerticalLine,
                        const std::vector< std::vector< std::tuple<point_t, point_t, std::string> > >& vec_DXF_HorizontalLine,
                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_LeftFoldLine,
                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_RightFoldLine,
                        const std::vector< std::vector< std::tuple<point_t, point_t, std::string> > > & vec_DXF_MidLine,
                        const std::vector< std::tuple<point_t, point_t, std::string> > & OtherLine,
                        const std::vector< std::tuple< point_t, double, std::string > > & CirecleHole,
                        const std::vector< std::tuple< point_t, point_t, std::string > > & RectingleHole
                    );

    //// ��һ�� ·���������� ��˳ʱ�뻹����ʱ��������Ƕ�
    std::string FirstPointRelativePositionInVector( const std::vector< std::pair< point_t, point_t > > & vec_DXF_Polyline_Point, 
                                                    const std::vector< std::pair< point_t, point_t > > & vec_DXF_DecorationSufacePolyline_Point
                                                    );

    //// ����"·��"�������泤������Ҫ�ĳ���ϵ��
    std::vector <double> PathLongContainShortSize(  const std::vector< std::pair< point_t, point_t > > & vec_PathDxfPoint, 
                                                const double & Thinkness, const double & LeftEdgeFoldLength, const double & RightEdgeFoldLength
                                                );

    //// ��һ�������ڶ���ߵĻ���˳�����õ� ��ʱ�뻭ͼ��·����˳ʱ�뻭ͼ�����档���Ӷ���ߵ� ����ʼ�㵽�����㡱 ������˳ʱ��ת���� �����Ӷ������ʼ����װ������ʼ�㡱 ������֮��ļнǣ�<180�Ȳ���Ҫ�����>180�Ƚ�װ����Ͱ��ӵ���β�㷴����
    void PolylineDrawDirections( std::vector< std::pair< point_t, point_t > > & vec_PathDxfPoint, 
                                    std::vector< std::pair< point_t, point_t > > & vec_PathDecorationSuface_Point, std::string VectorType 
                                );

    //// ·��ͼ���������չ涨����ƫ��֮��Ľ��㣬�����۱߶೤����ʲô�Ƕȣ�����ͨ��
    std::vector<point_t> HorizontalOffsetLineIntersection( const std::vector< std::pair< point_t, point_t > > & vec_PathDxfPoint, 
                                            const double & MoveDistance, const std::string & PathBendingDirection,
                                            const double & LeftEdgeFoldLength, const double & RightEdgeFoldLength 
                                            );

};
OtherSizeCalculate class_OtherSizeCalculate;



//// �������۽ǶȰ�����ϵ��
float OtherSizeCalculate::PositiveK1(float ThisCaseBendingSize_90, float Angle) {
    // ���Ƕ�ת��Ϊ����
    float AngleRadians = static_cast<float>(M_PI * Angle / 180.0);
    // ���㹫ʽ
    float K1 = ThisCaseBendingSize_90 * (1 / tan(AngleRadians / 2));
    // ����K1С���ĺ�һλ
    K1 = static_cast<float>(roundf(K1 * 10.0f) / 10.0f);

    return K1;
}
// int main() {
//     // ʾ���÷�
//     float K = 6.5; // ����Ը������ֵ
//     float Angle = 33; // �Ƕ��Զ�Ϊ��λ

//     float K1 = calculateK1(K, Angle);
//     std::cout << "K1 is: " << K1 << std::endl;

//     getchar();
//     return 0;
// }


//// ���㷴�۽ǶȰ�����ϵ��
float OtherSizeCalculate::NnegativeK2(float SheetThickness, float Angle, float K1Temp) {
    // ���Ƕ�ת��Ϊ����
    float angleRadians = static_cast<float>(Angle * M_PI / 180.0);
    // ����K2
    float K2 = SheetThickness * (1 / tan(angleRadians / 2)) - K1Temp;
    // ����K1��С�����һλ
    K2 = static_cast<float>(round(K2 * 10.0f) / 10.0f);

    return K2;
}
// int main() {
//     // ʾ���÷�
//     float t = 12;
//     float Angle = 166; // �Զ�Ϊ��λ
//     float K1 = 1.2;

//     float K2 = calculateK2(t, Angle, K1);
//     std::cout << "K2 is: " << K2 << std::endl;

//     getchar();
//     return 0;
// }



//// �����������ڵ�����ȫ���㼯��ǰ������������
void OtherSizeCalculate::MergeVectors( std::vector< std::tuple< point_t, point_t, std::string > >& vec_CurrentDxfResultLine, 
                                        std::vector< std::tuple< point_t, double, std::string > > & vec_CurrentDxfResultCircle,
                                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_LeftVerticalLine,
                                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_RightVerticalLine,
                                        const std::vector< std::vector< std::tuple<point_t, point_t, std::string> > >& vec_DXF_HorizontalLine,
                                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_LeftFoldLine,
                                        const std::vector< std::tuple< point_t, point_t, std::string > >& vec_DXF_RightFoldLine,
                                        const std::vector< std::vector< std::tuple<point_t, point_t, std::string> > > & vec_DXF_MidLine,
                                        const std::vector< std::tuple<point_t, point_t, std::string> > & OtherLine,
                                        const std::vector< std::tuple< point_t, double, std::string > > & CirecleHole,
                                        const std::vector< std::tuple< point_t, point_t, std::string > > & RectingleHole
                                    )
{
    // ��������Դ�����������ǵ�������ӵ�Ŀ��������
    if(!vec_DXF_LeftVerticalLine.empty())
    {
        for( auto & Element0 : vec_DXF_LeftVerticalLine )
        {
            vec_CurrentDxfResultLine.push_back( Element0 );
        }
    }
    if(!vec_DXF_RightVerticalLine.empty())
    {
        for( auto & Element0 : vec_DXF_RightVerticalLine )
        {
            vec_CurrentDxfResultLine.push_back( Element0 );
        }
    }
    if(!vec_DXF_HorizontalLine.empty())
    {
        for( size_t Order0 = 0; Order0 <= vec_DXF_HorizontalLine.size() - 1; ++Order0 )
        {

            auto & Element0 = vec_DXF_HorizontalLine[Order0];
            for( size_t Order1 = 0; Order1 <= Element0.size() - 1; ++Order1 )
            {
                auto & Element1 = Element0[Order1];
                vec_CurrentDxfResultLine.push_back( Element1 );
            }
        }
    }
    if(!vec_DXF_LeftFoldLine.empty())
    {
        for( auto & Element0 : vec_DXF_LeftFoldLine )
        {
            vec_CurrentDxfResultLine.push_back( Element0 );
        }
    }
    if(!vec_DXF_RightFoldLine.empty())
    {
        for( auto & Element0 : vec_DXF_RightFoldLine )
        {
            vec_CurrentDxfResultLine.push_back( Element0 );
        }
    }
    if(!vec_DXF_MidLine.empty())
    {
        for( size_t Order0 = 0; Order0 <= vec_DXF_MidLine.size() - 1; ++Order0 )
        {
            auto & Element0 = vec_DXF_MidLine[Order0];
            for( size_t Order1 = 0; Order1 <= Element0.size() - 1; ++Order1 )
            {
                auto & Element1 = Element0[Order1];
                vec_CurrentDxfResultLine.push_back( Element1 );
            }
        }
    }
    if(!OtherLine.empty())
    {
        for( size_t Order0 = 0; Order0 <= OtherLine.size() - 1; ++Order0 )
        {
            auto & Element0 = OtherLine[Order0];
            vec_CurrentDxfResultLine.push_back( Element0 );
        }
    }
    if(!CirecleHole.empty())
    {
        for( size_t Order0 = 0; Order0 <= CirecleHole.size() - 1; ++Order0 )
        {
            auto & Element0 = CirecleHole[Order0];
            vec_CurrentDxfResultCircle.push_back(Element0);
        }
    } 
    if(!RectingleHole.empty())
    {
        for( size_t Order0 = 0; Order0 <= RectingleHole.size() - 1; ++Order0 )
        {
            auto & Element0 = RectingleHole[Order0];
            vec_CurrentDxfResultLine.push_back(Element0);
        }
    } 
}









////// ��һ�� ·���������� ��˳ʱ�뻹����ʱ��������Ƕ�
//std::string OtherSizeCalculate::FirstPointRelativePositionInVector( const std::vector< std::pair< point_t, point_t > > & vec_DXF_Polyline_Point, 
//                                                                    const std::vector< std::pair< point_t, point_t > > & vec_DXF_DecorationSufacePolyline_Point )
//{
//    // ���� ��������֮���˳ʱ��нǣ����������ֱ�Ϊ��vec_DXF_Polyline_Point[0].second �� vec_DXF_Polyline_Point[0].first ---> vec_DXF_Polyline_Point[0].second �� vec_DXF_DecorationSufacePolyline_Point[0].first
//    // ���˳ʱ��н�<180��������ʱ�룻���˳ʱ��н�>180������˳ʱ�룻
//
//    double Angle = class_CalculateLineAndPoint.AngleBetweenTheTwoLinesClockwise(vec_DXF_Polyline_Point[0].first, vec_DXF_Polyline_Point[0].second, vec_DXF_DecorationSufacePolyline_Point[0].first);
//
//    if( Angle > 180 )
//    {
//        return "Clockwise";
//    }
//    else
//    {
//        return "Counterclockwise";
//    }
//}
//
//
//
//
////// ����"·��"�������泤������Ҫ�ĳ���ϵ��
//std::vector<double> OtherSizeCalculate::PathLongContainShortSize( const std::vector< std::pair< point_t, point_t > > & vec_PathDxfPoint, const double & Thinkness, const double & LeftEdgeFoldLength, const double & RightEdgeFoldLength )
//{
//    // ����һ�� ·�� ������ȥ����ܴ��ڵ��۱�
//    std::vector< std::pair< point_t, point_t > > vec_DXF_NewPolyline1_Point = vec_PathDxfPoint;
//
//    // ��Ű��ǳ���ϵ��
//    std::vector<double> LongContainShortSize;
//
//    if( LeftEdgeFoldLength != 0 )
//    {
//        vec_DXF_NewPolyline1_Point.erase(vec_DXF_NewPolyline1_Point.begin());
//    }
//    if( RightEdgeFoldLength != 0 )
//    {
//        vec_DXF_NewPolyline1_Point.pop_back();
//    }
//
//    for( size_t order0 = 0; order0 < vec_DXF_NewPolyline1_Point.size() - 1; ++order0 )
//    {
//        // ����ƫ��֮��������У�ÿ���������Ľ���
//        point_t ResultPoint = class_CalculateLineAndPoint.TwoLineIntersectionOrDistance(vec_DXF_NewPolyline1_Point[order0], vec_DXF_NewPolyline1_Point[order0+1]);
//
//        // ����һ�µ�ǰװ�������һ��װ�����˳ʱ��н�
//        double Angle = class_CalculateLineAndPoint.AngleBetweenTheTwoLinesClockwise(vec_DXF_NewPolyline1_Point[order0].first, vec_DXF_NewPolyline1_Point[order0].second, vec_DXF_NewPolyline1_Point[order0+1].second);
//
//        double LongParcelShortLength;
//        if( Angle >= 0 && Angle < 90 )
//        {
//            LongParcelShortLength = ( Thinkness / sin(Angle * M_PI / 180.0) ) + ( Thinkness / tan(Angle * M_PI / 180.0) );
//        }
//        else if( Angle >= 90 && Angle <= 180 )
//        {
//            LongParcelShortLength = Thinkness * cos( (Angle - 90) * M_PI / 180.0 );
//        }
//        else if( Angle > 180 && Angle <= 270 )
//        {
//            LongParcelShortLength = Thinkness * cos( (270 - Angle) * M_PI / 180.0 );
//        }
//        else if( Angle > 270 && Angle < 360 )
//        {
//            LongParcelShortLength = ( Thinkness / sin((360 - Angle) * M_PI / 180.0) ) + ( Thinkness / tan((360 - Angle) * M_PI / 180.0) );
//        }
//
//        LongContainShortSize.push_back(LongParcelShortLength);
//    }
//
//
//
//    return LongContainShortSize;
//}
//
//
//
//
////// ��һ�������ڶ���ߵĻ���˳�����õ� ��ʱ�뻭ͼ��·����˳ʱ�뻭ͼ�����档���Ӷ���ߵ� ����ʼ�㵽�����㡱 ������˳ʱ��ת���� �����Ӷ������ʼ����װ������ʼ�㡱 ������֮��ļнǣ�<180�Ȳ���Ҫ�����>180�Ƚ�װ����Ͱ��ӵ���β�㷴����
//void OtherSizeCalculate::PolylineDrawDirections( std::vector< std::pair< point_t, point_t > > & vec_DXF_Polyline_Point, std::vector< std::pair< point_t, point_t > > & vec_DXF_DecorationSufacePolyline_Point, std::string VectorType )
//{
//    // ���Ӷ���ߵĵ�һ����
//    point_t FirstLineStartPoint = vec_DXF_Polyline_Point[0].first;
//    // ���Ӷ���ߵ����һ����
//    point_t LastLineEndPoint = vec_DXF_Polyline_Point[vec_DXF_Polyline_Point.size()-1].second;
//    // װ����ĵ�һ����
//    point_t DecorationSufaceFirstLineStartPoint = vec_DXF_DecorationSufacePolyline_Point[0].first;
//
//    // ����˳ʱ���ת���Ƕ�
//    double Angle = class_CalculateLineAndPoint.AngleBetweenTheTwoLinesClockwise(LastLineEndPoint, FirstLineStartPoint, DecorationSufaceFirstLineStartPoint);
//
//    // ׼����ת
//    if( Angle > 180 && VectorType == "Plane" )
//    {
//        class_CalculateLineAndPoint.ReverseDataInVector ( vec_DXF_Polyline_Point );
//        class_CalculateLineAndPoint.ReverseDataInVector ( vec_DXF_DecorationSufacePolyline_Point );
//    }
//    if( Angle < 180 && VectorType == "Path" )
//    {
//        class_CalculateLineAndPoint.ReverseDataInVector ( vec_DXF_Polyline_Point );
//        class_CalculateLineAndPoint.ReverseDataInVector ( vec_DXF_DecorationSufacePolyline_Point );
//    }
//}
//
//
//
//
////// ·��ͼ���������չ涨����ƫ��֮��Ľ��㣬�����۱߶೤����ʲô�Ƕȣ�����ͨ��
//std::vector<point_t> OtherSizeCalculate::HorizontalOffsetLineIntersection( const std::vector< std::pair< point_t, point_t > > & vec_PathDxfPoint, 
//                                            const double & MoveDistance, const std::string & PathBendingDirection,
//                                            const double & LeftEdgeFoldLength, const double & RightEdgeFoldLength 
//                                            )
//{
//    // �����ߵ��۱���ȡ���������û���۱ߣ�ֱ�Ӽ�һ������20mm���۱ߣ�Ȼ�����Ϊ ��·�� ����
//    std::vector< std::pair< point_t, point_t > >  New_vec_PathDxfPoint = vec_PathDxfPoint;
//
//    if( LeftEdgeFoldLength == 0 )    // ������۱���0�����һ���߾���·����
//    {
//        // �����һ��·���ߵ�б��
//        std::string FirstLine_k = class_CalculateLineAndPoint.CalaculateLine_K( New_vec_PathDxfPoint[0].first, New_vec_PathDxfPoint[0].second );
//        // �ο���Ϊ��һ��·���ߵ���ʼ��
//        point_t ReferencePoint = New_vec_PathDxfPoint[0].first;
//        // �黯�ľ���
//        double Distance = 20;
//        // �߶���ֹ���ǵ�һ��·���ߵ���ֹ��
//        point_t LineEndPoint = New_vec_PathDxfPoint[0].second;
//        // �õ�·���ߵĻ�ͼ����
//        std::string Direction = PathBendingDirection;
//        // ������۱���0�����黯��20mm���۱߼ӽ�ȥ��������Ӧ�ĵ�
//        point_t LeftEdgeFoldStartPoint = class_CalculateLineAndPoint.SolutionsForFixedDistancesOfReferencePoints( FirstLine_k, ReferencePoint, Distance, LineEndPoint, Direction);
//        point_t LeftEdgeFoldEndPoint = New_vec_PathDxfPoint[0].first;
//
//        New_vec_PathDxfPoint.insert( New_vec_PathDxfPoint.begin(), std::make_pair(LeftEdgeFoldStartPoint, LeftEdgeFoldEndPoint) );
//    }
//    if( RightEdgeFoldLength == 0 )  // ������۱���0�����һ���߾���·����
//    {
//        // ���һ��������Kֵ
//        std::string FirstLine_k = class_CalculateLineAndPoint.CalaculateLine_K( New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1].first, New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1].second );
//        // �ο�����Ҫ�����һ���߶ε���ֹ��
//        point_t ReferencePoint = New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1].second;
//        double Distance = 20;
//        // �߶ε���ֹ����������˳ʱ�뻹����ʱ�룬��������ط�����ֹ����Ҫʹ�����һ���߶ε���ʼ��
//        point_t LineEndPoint = New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1].first;
//        // ����ط���Ϊ�ж���ʽ�������ˣ�����������Ҫ��֮ǰ�� PathBendingDirection �պ��෴
//        std::string Direction;
//        if( PathBendingDirection == "Counterclockwise" )
//        {
//            Direction = "Clockwise";
//        }
//        else
//        {
//            Direction = "Counterclockwise";
//        }
//        // ���۱ߵ���ʼ�������һ����������ֹ�㣬���۱ߵ���ֹ������������µ�
//        point_t LeftEdgeFoldStartPoint = New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1].second;
//        point_t LeftEdgeFoldEndPoint = class_CalculateLineAndPoint.SolutionsForFixedDistancesOfReferencePoints( FirstLine_k, ReferencePoint, Distance, LineEndPoint, Direction);
//
//        New_vec_PathDxfPoint.push_back( std::make_pair(LeftEdgeFoldStartPoint, LeftEdgeFoldEndPoint) );
//    }
//
//    // ��ʼ��һ��������߶ε����飬�߶��б��еĵ�ֻ�����˼򵥵�ƫ�ƣ�������⽻�㣬�����Ȱ������۱ߵ�������ӽ�ȥ
//    std::vector< std::pair<point_t,point_t> > ResultLine;
//    // �����۱���Ϊ ResultLine �����ĵ�һ����
//    ResultLine.push_back( New_vec_PathDxfPoint[0] );
//    // ��ʼƫ��������⽻�㣬ÿ��ѭ��ֻȷ����һ�������Ľ�����͵�ǰ�����Ŀ�ʼ�㣬�������еĵ�2��Ԫ�ؿ�ʼ���������ڶ���Ԫ�ؽ�������Ϊ����һ�����������۱�
//    for( size_t order0 = 1; order0 < New_vec_PathDxfPoint.size()-1; ++order0 )
//    {
//        // �ѵ�ǰ�߶εĵ��ó���
//        point_t OrderLineStartPoint = New_vec_PathDxfPoint[order0].first;
//        point_t OrderLineEndPoint = New_vec_PathDxfPoint[order0].second;
//
//        // ���� ·�� �ߵ�б��
//        std::string OrderLine_k = class_CalculateLineAndPoint.CalaculateLine_K( New_vec_PathDxfPoint[order0].first, New_vec_PathDxfPoint[order0].second );
//        // �ο����� ·�� �ߵ���ʼ��
//        point_t ReferencePoint = New_vec_PathDxfPoint[order0].first;
//        // �ƶ��ľ����Ǵ���� MoveDistance
//        double Distance = MoveDistance;
//        // ��������ֹ���� ·�� �ߵ���ֹ��
//        point_t LineEndPoint = New_vec_PathDxfPoint[order0].second;
//        // ƫ�Ƶ�ķ������������䷽����ͬ
//        std::string Direction = PathBendingDirection;
//        // �����ƫ��֮��ĵ�
//        point_t PointAfterMove = class_CalculateLineAndPoint.SolutionsForFixedDistancesOfReferencePoints( OrderLine_k, ReferencePoint, Distance, LineEndPoint, Direction);
//        // �Ե�ǰ ·�� �߶ε���ʼ����Ϊ�ο��㣬����ƫ�ƾ��룬�γ�ƫ��֮����߶�
//        double XDirectionMoveDistance = PointAfterMove.x - OrderLineStartPoint.x;
//        double YDirectionMoveDistance = PointAfterMove.y - OrderLineStartPoint.y;
//        // �õ�ƫ��֮���߶ε���ʼ�����ֹ��
//        point_t ResultLineStartPoint = PointAfterMove;
//
//        point_t ResultLineEndPoint = { OrderLineEndPoint.x + XDirectionMoveDistance, OrderLineEndPoint.y + YDirectionMoveDistance };
//        ResultLine.push_back( std::make_pair( ResultLineStartPoint, ResultLineEndPoint ) );
//    }
//    // �����۱���Ϊ ResultLine ���һ����
//    ResultLine.push_back( New_vec_PathDxfPoint[New_vec_PathDxfPoint.size()-1] );
//
//    // ��ʼ��һ������б�
//    std::vector<point_t> ResultPoint;
//    for( size_t order0 = 0; order0 < ResultLine.size()-1; ++order0 )
//    {
//        // ���㵱ǰ��������һ�������Ľ��㣬��Ϊ�����Խ���б���и�ֵ
//        ResultPoint.push_back( class_CalculateLineAndPoint.TwoLineIntersectionOrDistance(ResultLine[order0], ResultLine[order0+1]) );
//    }
//
//    return ResultPoint;
//
//}





#endif
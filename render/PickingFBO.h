#pragma once
#include "FBO.h"
#include <QPoint> 
#include <cstdint>
#include <vector>

class PickingFBO : public FBO {
public:
    uint32_t ReadFaceID(int x, int y) const;
    void     ReadRegion(int x0, int y0, int x1, int y1,
        std::vector<uint32_t>& outIDs) const;

    // 在 searchRadius 像素范围内找距离 (cx,cy) 最近的非背景像素
    // 返回屏幕坐标；若范围内无模型则返回 (-1,-1)
    QPoint   FindNearestPixel(int cx, int cy, int searchRadius = 80) const;

    // 读 picking FBO 自身的深度值（0~1），屏幕坐标输入
    float    ReadDepth(int x, int y) const;
};
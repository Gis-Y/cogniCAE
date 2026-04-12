#include "PickingFBO.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <algorithm>
#include <unordered_set>

static QOpenGLFunctions_3_3_Core* GL() {
    auto* ctx = QOpenGLContext::currentContext();
    if (!ctx) return nullptr;
    static QOpenGLFunctions_3_3_Core* s_funcs = nullptr;
    static QOpenGLContext* s_ctx = nullptr;
    if (s_ctx != ctx) {
        auto* f = ctx->versionFunctions<QOpenGLFunctions_3_3_Core>();
        if (!f) return nullptr;
        f->initializeOpenGLFunctions();
        s_funcs = f; s_ctx = ctx;
    }
    return s_funcs;
}

uint32_t PickingFBO::ReadFaceID(int x, int y) const {
    auto* gl = GL(); if (!gl || !m_fbo) return 0;
    if (m_w <= 0 || m_h <= 0) return 0;

    gl->glFlush();

    int gy = std::clamp(m_h - 1 - y, 0, m_h - 1);
    x = std::clamp(x, 0, m_w - 1);

    gl->glPixelStorei(GL_PACK_ALIGNMENT, 1);         // ← 同样修复
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, m_fbo);
    unsigned char px[3] = {};
    gl->glReadPixels(x, gy, 1, 1, GL_RGB, GL_UNSIGNED_BYTE, px);
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, s_defaultFBO);
    gl->glPixelStorei(GL_PACK_ALIGNMENT, 4);

    return (uint32_t(px[0]) << 16) | (uint32_t(px[1]) << 8) | uint32_t(px[2]);
}

void PickingFBO::ReadRegion(int x0, int y0, int x1, int y1,
    std::vector<uint32_t>& outIDs) const {
    auto* gl = GL(); if (!gl || !m_fbo) return;

    // m_w/m_h 为 0 时 clamp 的 hi < lo 会 UB，提前保护
    if (m_w <= 0 || m_h <= 0) return;

    int gx0 = std::clamp(std::min(x0, x1), 0, m_w - 1);
    int gx1 = std::clamp(std::max(x0, x1), 0, m_w - 1);
    int gy0 = m_h - 1 - std::clamp(std::max(y0, y1), 0, m_h - 1);
    int gy1 = m_h - 1 - std::clamp(std::min(y0, y1), 0, m_h - 1);
    int rw = gx1 - gx0 + 1;
    int rh = gy1 - gy0 + 1;
    if (rw <= 0 || rh <= 0) return;

    // ── 关键修复：关闭行对齐，buf 大小才和实际写入匹配 ──────────
    gl->glPixelStorei(GL_PACK_ALIGNMENT, 1);

    std::vector<unsigned char> buf(rw * rh * 3);
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, m_fbo);
    gl->glReadPixels(gx0, gy0, rw, rh, GL_RGB, GL_UNSIGNED_BYTE, buf.data());
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, s_defaultFBO);

    // 恢复默认对齐，避免影响其他 GL 调用
    gl->glPixelStorei(GL_PACK_ALIGNMENT, 4);

    std::unordered_set<uint32_t> seen;
    for (int p = 0; p < rw * rh; ++p) {
        uint32_t id = (uint32_t(buf[p * 3]) << 16)
            | (uint32_t(buf[p * 3 + 1]) << 8)
            | uint32_t(buf[p * 3 + 2]);
        if (id != 0) seen.insert(id);
    }
    outIDs.assign(seen.begin(), seen.end());
}

QPoint PickingFBO::FindNearestPixel(int cx, int cy, int searchRadius) const {
    auto* gl = GL();
    if (!gl || !m_fbo || m_w <= 0 || m_h <= 0) return { -1, -1 };
    gl->glFinish();
    // 屏幕空间采样矩形
    int sx0 = std::clamp(cx - searchRadius, 0, m_w - 1);
    int sx1 = std::clamp(cx + searchRadius, 0, m_w - 1);
    int sy0 = std::clamp(cy - searchRadius, 0, m_h - 1);  // 屏幕上方
    int sy1 = std::clamp(cy + searchRadius, 0, m_h - 1);  // 屏幕下方
    int rw = sx1 - sx0 + 1;
    int rh = sy1 - sy0 + 1;
    if (rw <= 0 || rh <= 0) return { -1, -1 };

    // GL 坐标原点在左下，screen sy1（最大screen y）对应最小 GL y
    int glYBottom = m_h - 1 - sy1;

    gl->glPixelStorei(GL_PACK_ALIGNMENT, 1);
    std::vector<unsigned char> buf(rw * rh * 3);
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, m_fbo);
    gl->glReadPixels(sx0, glYBottom, rw, rh, GL_RGB, GL_UNSIGNED_BYTE, buf.data());
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, s_defaultFBO);
    gl->glPixelStorei(GL_PACK_ALIGNMENT, 4);

    // buf row 0 = GL y_bottom = screen sy1
    // screen_y = sy1 - row
    // screen_x = sx0 + col
    int bestDist2 = INT_MAX;
    int bestSX = -1, bestSY = -1;

    for (int r = 0; r < rh; ++r) {
        for (int c = 0; c < rw; ++c) {
            int idx = (r * rw + c) * 3;
            if (buf[idx] == 0 && buf[idx + 1] == 0 && buf[idx + 2] == 0) continue;

            int sx = sx0 + c;
            int sy = sy1 - r;
            int dx = sx - cx, dy = sy - cy;
            int d2 = dx * dx + dy * dy;
            if (d2 < bestDist2) {
                bestDist2 = d2;
                bestSX = sx; bestSY = sy;
            }
        }
    }
    return { bestSX, bestSY };
}

float PickingFBO::ReadDepth(int x, int y) const {
    auto* gl = GL();
    if (!gl || !m_fbo || m_w <= 0 || m_h <= 0) return 1.0f;

    x = std::clamp(x, 0, m_w - 1);
    int gy = std::clamp(m_h - 1 - y, 0, m_h - 1);

    float depth = 1.0f;
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, m_fbo);
    gl->glReadPixels(x, gy, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &depth);
    gl->glBindFramebuffer(GL_READ_FRAMEBUFFER, s_defaultFBO);
    return depth;
}
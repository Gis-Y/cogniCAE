#include "FBO.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <QDebug>

unsigned int FBO::s_defaultFBO = 0;

static QOpenGLFunctions_3_3_Core* GL() {
    auto* ctx = QOpenGLContext::currentContext();
    if (!ctx) return nullptr;
    static QOpenGLFunctions_3_3_Core* s_funcs = nullptr;
    static QOpenGLContext* s_ctx = nullptr;
    if (s_ctx != ctx) {
        auto* f = ctx->versionFunctions<QOpenGLFunctions_3_3_Core>();
        if (!f) { qWarning() << "[GL] QOpenGLFunctions_3_3_Core unavailable"; return nullptr; }
        f->initializeOpenGLFunctions();
        s_funcs = f;
        s_ctx = ctx;
    }
    return s_funcs;
}

bool FBO::Create(int w, int h, unsigned int fmt) {
    m_w = w; m_h = h; m_fmt = fmt;
    auto* gl = GL(); if (!gl) return false;

    gl->glGenFramebuffers(1, &m_fbo);
    gl->glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);

    gl->glGenTextures(1, &m_colorTex);
    gl->glBindTexture(GL_TEXTURE_2D, m_colorTex);
    gl->glTexImage2D(GL_TEXTURE_2D, 0, (GLint)fmt, w, h, 0,
        GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    gl->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    gl->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    gl->glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
        GL_TEXTURE_2D, m_colorTex, 0);

    gl->glGenRenderbuffers(1, &m_depthRBO);
    gl->glBindRenderbuffer(GL_RENDERBUFFER, m_depthRBO);

    gl->glRenderbufferStorage(GL_RENDERBUFFER,
        GL_DEPTH32F_STENCIL8,   // 原来 GL_DEPTH24_STENCIL8
        w, h);
    gl->glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
        GL_RENDERBUFFER, m_depthRBO);

    GLenum status = gl->glCheckFramebufferStatus(GL_FRAMEBUFFER);
    gl->glBindFramebuffer(GL_FRAMEBUFFER, s_defaultFBO);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
        qWarning() << "[FBO] Incomplete, status=" << status;
        return false;
    }
    return true;
}

void FBO::Destroy() {
    auto* gl = GL(); if (!gl) return;
    if (m_fbo) { gl->glDeleteFramebuffers(1, &m_fbo);      m_fbo = 0; }
    if (m_colorTex) { gl->glDeleteTextures(1, &m_colorTex); m_colorTex = 0; }
    if (m_depthRBO) { gl->glDeleteRenderbuffers(1, &m_depthRBO); m_depthRBO = 0; }
}

void FBO::Resize(int w, int h) {
    if (w == m_w && h == m_h) return;
    Destroy(); Create(w, h, m_fmt);
}

void FBO::Bind() const {
    auto* gl = GL(); if (!gl) return;
    gl->glBindFramebuffer(GL_FRAMEBUFFER, m_fbo);
    // 必须显式指定 draw buffer，否则某些驱动不写入颜色附件
    GLenum drawBuf = GL_COLOR_ATTACHMENT0;
    gl->glDrawBuffers(1, &drawBuf);
    gl->glViewport(0, 0, m_w, m_h);
}
void FBO::Unbind() const {
    auto* gl = GL(); if (!gl) return;
    gl->glBindFramebuffer(GL_FRAMEBUFFER, s_defaultFBO);
}
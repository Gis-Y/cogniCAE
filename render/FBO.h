#pragma once

// No Qt/GL headers in this file — zero MSVC template-parse risk.

class FBO {
public:
    FBO() = default;
    ~FBO() = default;

    bool Create(int w, int h, unsigned int internalFormat = 0x8058u); // GL_RGBA8
    void Destroy();
    void Resize(int w, int h);
    void Bind() const;
    void Unbind() const;
    static void         SetDefaultFBO(unsigned int fbo) { s_defaultFBO = fbo; }
    static unsigned int DefaultFBO() { return s_defaultFBO; }

    unsigned int ColorTexture() const { return m_colorTex; }
    int  Width()   const { return m_w; }
    int  Height()  const { return m_h; }
    bool IsValid() const { return m_fbo != 0; }

protected:
    unsigned int m_fbo = 0;
    unsigned int m_colorTex = 0;
    unsigned int m_depthRBO = 0;
    int          m_w = 0, m_h = 0;
    unsigned int m_fmt = 0x8058u;
    static unsigned int s_defaultFBO;
};
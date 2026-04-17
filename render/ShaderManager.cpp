#include "render/ShaderManager.h"
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLContext>
#include <QDebug>
#include <vector>

static QOpenGLFunctions_3_3_Core* GL() {
    auto* ctx = QOpenGLContext::currentContext();
    if (!ctx) return nullptr;
    static QOpenGLFunctions_3_3_Core* s_funcs = nullptr;
    static QOpenGLContext* s_ctx = nullptr;
    if (s_ctx != ctx) {
        auto* f = ctx->versionFunctions<QOpenGLFunctions_3_3_Core>();
        if (!f) { qWarning() << "[GL] unavailable"; return nullptr; }
        f->initializeOpenGLFunctions();
        s_funcs = f; s_ctx = ctx;
    }
    return s_funcs;
}

// ── Phong（面渲染，多选纹理）────────────────────────────────────────────────
const char* ShaderManager::s_phongVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=1) in vec3  aNormal;
layout(location=2) in vec3  aColor;
layout(location=3) in float aFaceIDf;

uniform mat4  uMVP;
uniform mat4  uModel;
uniform float uHoverIDf;

uniform usampler1D uSelMaskTex;
uniform int        uSelMaskTexSize;
uniform int        uSelMaskMinID;
uniform int uRenderMode;   // 0=正常 1=线框 2=着色

out vec3 vColor;
out vec3 vNormal;
out vec3 vFragPos;
flat out float vIsHighlight;   // 0=普通 1=选中 2=hover

bool IsSelected(uint myID) {
    int offset = int(myID) - uSelMaskMinID;
    if (offset < 0) return false;
    int texIdx = offset / 32;
    int bitIdx = offset % 32;
    if (texIdx >= uSelMaskTexSize) return false;
    uint word = texelFetch(uSelMaskTex, texIdx, 0).r;
    return (word >> uint(bitIdx) & 1u) != 0u;
}

// 让颜色看起来干净通透：轻微降饱和 + 亮度提到 [0.72, 0.94]
vec3 ToneColor(vec3 c) {
    float lum = dot(c, vec3(0.299, 0.587, 0.114));
    // 降到 80% 饱和（原色 → 略柔和，但不发灰）
    vec3 desat = mix(vec3(lum), c, 0.80);
    // 把整体亮度推到 [0.72, 0.94]，暗面不死黑，亮面不爆白
    float newLum = dot(desat, vec3(0.299, 0.587, 0.114));
    float target = clamp(newLum, 0.72, 0.94);
    return clamp(desat * (target / max(newLum, 0.001)), 0.0, 1.0);
}

void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    vFragPos    = vec3(uModel * vec4(aPos, 1.0));
    vNormal     = normalize(mat3(uModel) * aNormal);

    uint  myID  = uint(aFaceIDf + 0.5);
    float hovID = round(uHoverIDf);
    bool  isSel = (uSelMaskTexSize > 0) && IsSelected(myID);
    bool  isHov = (hovID > 0.5 && abs(float(myID) - hovID) < 0.5);

    if      (isSel) { vColor = vec3(1.0,  0.55, 0.0);  vIsHighlight = 1.0; }
    else if (isHov) { vColor = vec3(0.75, 0.0,  1.0); vIsHighlight = 1.0; }
    else if (uRenderMode == 1) { vColor = vec3(0.08, 0.08, 0.08); vIsHighlight = 0.0; } // 线框黑色
    else if (uRenderMode == 2) { vColor = vec3(0.78, 0.80, 0.83); vIsHighlight = 0.0; } // 着色模式传银色给frag
    else            { vColor = ToneColor(aColor);     vIsHighlight = 0.0; }
}
)GLSL";

const char* ShaderManager::s_phongFrag = R"GLSL(
#version 330 core
in  vec3 vColor;
in  vec3 vNormal;
in  vec3 vFragPos;
flat in float vIsHighlight;    // ← 新增
uniform int uRenderMode;  //着色器模式
out vec4 fragColor;

uniform vec3 uLightDir;
uniform vec3 uViewPos;

void main() {
    // 选中/hover：绕过光照，直接输出高亮原色
    // 避免被 ambient*0.42 系数压暗
    if (vIsHighlight > 0.5) {
        fragColor = vec4(vColor, 1.0);
        return;
    }


    // 着色叠加边线：纯黑
    if (uRenderMode == 3) {
        fragColor = vec4(0.08, 0.08, 0.08, 1.0);
        return;
    }



    // 线框模式：颜色已在 vert 里设好，直接走光照
    // 正常模式：走完整 phong
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;

    vec3 L  = normalize(-uLightDir);
    vec3 V  = normalize(uViewPos - vFragPos);
    vec3 H  = normalize(L + V);

    // 主光 + 补光（从左下方补，营造体积感）
    float diff  = max(dot(N, L), 0.0);
    vec3  Lfill = normalize(vec3(-L.x * 0.6, -abs(L.y), -L.z * 0.6));
    float fill  = max(dot(N, Lfill), 0.0) * 0.28;

    // 高光：较紧实，像喷漆塑料
    float spec  = pow(max(dot(N, H), 0.0), 64.0) * 0.45;

    // Fresnel 边缘光：让不同零件在交界处自然分离
    float fresnel = pow(1.0 - max(dot(N, V), 0.0), 4.0) * 0.12;

    // 环境光稍低，让主光差产生立体感
    float ambient = 0.42;

    

    if (uRenderMode == 2) {
        if (!gl_FrontFacing) {
            // 背面：荧光绿 + 光照
            vec3 col = vec3(0.0, 0.88, 0.28)
                     * (ambient + diff * 0.65 + fill)
                     + vec3(spec + fresnel);
            fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
            return;
        }

        // ── Rhino Arctic 风格银色 ────────────────────────────────────
        // 1. 底色：略带冷调的近白色
        vec3 baseLight  = vec3(0.96, 0.96, 0.98);  // 受光面：冷白
        vec3 baseShadow = vec3(0.62, 0.64, 0.68);  // 阴影面：冷蓝灰

        // 2. 三点光照
        //    主光（从右上方）
        float key  = max(dot(N, L), 0.0);
        //    补光（从左下方，约主光 45%）
        vec3  Lf   = normalize(vec3(-L.x*0.8, -L.y*0.6, -L.z*0.8));
        float fill2 = max(dot(N, Lf), 0.0) * 0.45;
        //    顶光（从正上方，模拟天光）
        vec3  Lsky = normalize(vec3(0.0, 1.0, 0.2));
        float sky  = max(dot(N, Lsky), 0.0) * 0.20;

        // 3. 用漫反射强度在冷白和蓝灰之间插值（模拟 AO 过渡）
        float lit  = clamp(key * 0.70 + fill2 + sky, 0.0, 1.0);
        vec3  base = mix(baseShadow, baseLight, lit);

        // 4. 高光：紧实，微偏暖（类似铝合金）
        float specS = pow(max(dot(N, H), 0.0), 96.0) * 0.55;
        vec3  specColor = vec3(1.0, 0.98, 0.94);   // 暖白高光

        // 5. Fresnel 边缘暗化（Rhino Arctic 边缘变深的关键）
        float rimDark = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.18;

        // 6. 较高环境光，阴影不死黑
        float amb2 = 0.55;

        vec3 col = base * (amb2 + lit * 0.50) 
                 + specColor * specS 
                 - vec3(rimDark);   // 边缘减暗
        fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
        return;
    }



    vec3 col = vColor * (ambient + diff * 0.65 + fill)
             + vec3(spec + fresnel);

    fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
}
)GLSL";

// ── 面 Picking ───────────────────────────────────────────────────────────────
const char* ShaderManager::s_pickVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=3) in float aFaceIDf;
uniform mat4 uMVP;
flat out float vFaceIDf;
void main() { gl_Position = uMVP * vec4(aPos,1.0); vFaceIDf = aFaceIDf; }
)GLSL";

const char* ShaderManager::s_pickFrag = R"GLSL(
#version 330 core
flat in  float vFaceIDf;
out vec4  fragColor;
void main() {
    uint id = uint(vFaceIDf + 0.5);
    fragColor = vec4(float((id>>16u)&0xFFu)/255.0,
                     float((id>> 8u)&0xFFu)/255.0,
                     float( id      &0xFFu)/255.0, 1.0);
}
)GLSL";

// ── 边彩色渲染（自由边=红，内边=灰，共享边=深灰，选中=亮绿，hover=紫）──────
const char* ShaderManager::s_edgeVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=1) in float aCompactIDf;
layout(location=2) in float aEdgeTypef;

uniform mat4       uMVP;
uniform usampler1D uEdgeSelTex;
uniform int        uEdgeSelTexSize;  // = maxCompactID，每 texel 一条边
uniform float      uEdgeHoverIDf;
uniform int        uIsEdgeMode;

flat out vec3  vColor;
flat out float vIsSel;   // 传给 frag，选中边做深度偏移

bool IsEdgeSel(uint myID) {
    if (myID < 1u || int(myID) > uEdgeSelTexSize) return false;
    return texelFetch(uEdgeSelTex, int(myID) - 1, 0).r > 0u;
}

void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);

    uint myID  = uint(aCompactIDf + 0.5);
    bool isSel = (uEdgeSelTexSize > 0) && IsEdgeSel(myID);
    bool isHov = (uEdgeHoverIDf > 0.5 &&
                  abs(aCompactIDf - uEdgeHoverIDf) < 0.5);
    int  et    = int(aEdgeTypef + 0.5);

    vIsSel = isSel ? 1.0 : 0.0;

    if      (isSel) vColor = vec3(1.0,  0.55, 0.0);
    else if (isHov) vColor = vec3(0.75, 0.0,  1.0);
    else if (uIsEdgeMode == 1) {
        if      (et==0) vColor = vec3(0.95, 0.15, 0.15);
        else if (et==1) vColor = vec3(0.75, 0.75, 0.78);
        else            vColor = vec3(0.65, 0.82, 0.30);
    } else {
        vColor = vec3(0.22, 0.24, 0.28);
    }
}
)GLSL";

const char* ShaderManager::s_edgeFrag = R"GLSL(
#version 330 core
flat in  vec3  vColor;
flat in  float vIsSel;
out vec4 fragColor;
void main() {
    // 选中边加粗：通过 gl_LineWidth 已在 C++ 里控制，这里直接输出
    fragColor = vec4(vColor, 1.0);
}
)GLSL";

// ── 坐标轴 ───────────────────────────────────────────────────────────────────
const char* ShaderManager::s_axesVert = R"GLSL(
#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aColor;
uniform mat4 uMVP;
out vec3 vColor;
void main() { gl_Position = uMVP * vec4(aPos,1.0); vColor = aColor; }
)GLSL";

const char* ShaderManager::s_axesFrag = R"GLSL(
#version 330 core
in  vec3 vColor;
out vec4 fragColor;
void main() { fragColor = vec4(vColor, 1.0); }
)GLSL";

// ── 边 Picking（compactID 编码为 RGB）────────────────────────────────────────
const char* ShaderManager::s_edgePickVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=1) in float aCompactIDf;
uniform mat4 uMVP;
flat out float vCompactIDf;
void main() { gl_Position = uMVP * vec4(aPos,1.0); vCompactIDf = aCompactIDf; }
)GLSL";

const char* ShaderManager::s_edgePickFrag = R"GLSL(
#version 330 core
flat in  float vCompactIDf;
out vec4  fragColor;
void main() {
    uint id = uint(vCompactIDf + 0.5);
    fragColor = vec4(float((id>>16u)&0xFFu)/255.0,
                     float((id>> 8u)&0xFFu)/255.0,
                     float( id      &0xFFu)/255.0, 1.0);
}
)GLSL";

// ─────────────────────────────────────────────────────────────────────────────
ShaderManager::ShaderManager() { for (int i = 0; i < 5; ++i) m_prog[i] = 0; }

bool ShaderManager::Init() {
    m_prog[PHONG] = Compile(s_phongVert, s_phongFrag, "Phong");
    m_prog[PICKING] = Compile(s_pickVert, s_pickFrag, "Picking");
    m_prog[SHADER_EDGE] = Compile(s_edgeVert, s_edgeFrag, "Edge");
    m_prog[AXES] = Compile(s_axesVert, s_axesFrag, "Axes");
    m_prog[EDGE_PICKING] = Compile(s_edgePickVert, s_edgePickFrag, "EdgePicking");
    for (int i = 0; i < 5; ++i) if (!m_prog[i]) return false;
    return true;
}

void ShaderManager::Destroy() {
    auto* gl = GL(); if (!gl) return;
    for (int i = 0; i < 5; ++i) { gl->glDeleteProgram(m_prog[i]); m_prog[i] = 0; }
}
void ShaderManager::Use(int s) {
    auto* gl = GL(); if (!gl) return;
    gl->glUseProgram(m_prog[s]);
}
unsigned int ShaderManager::GetProg(int s) const { return m_prog[s]; }
int ShaderManager::Loc(int s, const char* name) {
    auto* gl = GL(); if (!gl) return -1;
    return gl->glGetUniformLocation(m_prog[s], name);
}
void ShaderManager::SetMat4(int s, const char* n, const float* m) {
    auto* gl = GL(); if (!gl) return;
    gl->glUniformMatrix4fv(Loc(s, n), 1, GL_FALSE, m);
}
void ShaderManager::SetMat3(int s, const char* n, const float* m) {
    auto* gl = GL(); if (!gl) return;
    gl->glUniformMatrix3fv(Loc(s, n), 1, GL_FALSE, m);
}
void ShaderManager::SetVec3(int s, const char* n, float x, float y, float z) {
    auto* gl = GL(); if (!gl) return;
    float v[3] = { x,y,z }; gl->glUniform3fv(Loc(s, n), 1, v);
}
void ShaderManager::SetFloat(int s, const char* n, float v) {
    auto* gl = GL(); if (!gl) return;
    gl->glUniform1f(Loc(s, n), v);
}
void ShaderManager::SetUInt(int s, const char* n, unsigned int v) {
    auto* gl = GL(); if (!gl) return;
    gl->glUniform1ui(Loc(s, n), v);
}
void ShaderManager::SetInt(int s, const char* n, int v) {
    auto* gl = GL(); if (!gl) return;
    gl->glUniform1i(Loc(s, n), v);
}
void ShaderManager::SetUIntArray(int s, const char* n, const unsigned int* d, int c) {
    auto* gl = GL(); if (!gl) return;
    GLint loc = Loc(s, n); if (loc >= 0) gl->glUniform1uiv(loc, c, d);
}
void ShaderManager::SetFloatID(int s, const char* n, unsigned int id) {
    SetFloat(s, n, (float)id);
}
void ShaderManager::SetFloatIDArray(int s, const char* n, const unsigned int* ids, int count) {
    std::vector<float> fids(count);
    for (int i = 0; i < count; ++i) fids[i] = (float)ids[i];
    auto* gl = GL(); if (!gl) return;
    GLint loc = Loc(s, n); if (loc >= 0) gl->glUniform1fv(loc, count, fids.data());
}

unsigned int ShaderManager::Compile(const char* vert, const char* frag, const char* label) {
    auto* gl = GL(); if (!gl) return 0;
    auto compile = [&](GLenum type, const char* src) -> GLuint {
        GLuint sh = gl->glCreateShader(type);
        gl->glShaderSource(sh, 1, &src, nullptr);
        gl->glCompileShader(sh);
        GLint ok; gl->glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char buf[2048]; gl->glGetShaderInfoLog(sh, sizeof(buf), nullptr, buf);
            qWarning() << "[Shader]" << label
                << (type == GL_VERTEX_SHADER ? "vert" : "frag") << ":\n" << buf;
            gl->glDeleteShader(sh); return 0u;
        }
        return sh;
        };
    GLuint v = compile(GL_VERTEX_SHADER, vert);
    GLuint f = compile(GL_FRAGMENT_SHADER, frag);
    if (!v || !f) { gl->glDeleteShader(v); gl->glDeleteShader(f); return 0; }
    GLuint prog = gl->glCreateProgram();
    gl->glAttachShader(prog, v); gl->glAttachShader(prog, f);
    gl->glLinkProgram(prog);
    GLint ok; gl->glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char buf[1024]; gl->glGetProgramInfoLog(prog, sizeof(buf), nullptr, buf);
        qWarning() << "[Shader]" << label << "link:\n" << buf; prog = 0;
    }
    gl->glDeleteShader(v); gl->glDeleteShader(f);
    return prog;
}
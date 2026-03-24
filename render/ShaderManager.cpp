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

// ── Phong ─────────────────────────────────────────────────────────────────────
// attrib 3 = float faceID (encoded as float, no uint attrib driver issues)
// uniforms use float IDs to match
const char* ShaderManager::s_phongVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=1) in vec3  aNormal;
layout(location=2) in vec3  aColor;
layout(location=3) in float aFaceIDf;

uniform mat4  uMVP;
uniform mat4  uModel;
uniform float uHoverIDf;

// ── 多选高亮：选中 ID 存在 1D 纹理里 ────────────────────────────
uniform usampler1D uSelectionTex;   // GL_R32UI 格式
uniform int        uSelectionCount; // 当前选中数量

out vec3 vColor;
out vec3 vNormal;
out vec3 vFragPos;

bool IsSelected(uint myID) {
    // 线性搜索纹理中的 ID 列表
    for (int i = 0; i < uSelectionCount; ++i) {
        uint sid = texelFetch(uSelectionTex, i, 0).r;
        if (sid == myID) return true;
    }
    return false;
}

void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    vFragPos    = vec3(uModel * vec4(aPos, 1.0));
    vNormal     = normalize(mat3(uModel) * aNormal);

    uint  myID    = uint(aFaceIDf + 0.5);
    float hovID   = round(uHoverIDf);
    bool  isHover = (hovID > 0.5 && abs(float(myID) - hovID) < 0.5);
    bool  isSel   = (uSelectionCount > 0) && IsSelected(myID);

    if      (isSel)   vColor = vec3(1.0,  0.45, 0.0);
    else if (isHover) vColor = vec3(0.72, 0.25, 1.0);
    else              vColor = clamp(aColor * 1.4 + 0.12, 0.0, 1.0);
}
)GLSL";

// ShaderManager.cpp — s_phongFrag
const char* ShaderManager::s_phongFrag = R"GLSL(
#version 330 core
in  vec3 vColor;
in  vec3 vNormal;
in  vec3 vFragPos;
out vec4 fragColor;

uniform vec3 uLightDir;   // 主光方向（已归一化）
uniform vec3 uViewPos;

void main() {
    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;

    // ── 主光（key light，右上方）─────────────────────────────
    vec3 L1 = normalize(-uLightDir);
    float diff1 = max(dot(N, L1), 0.0);

    // ── 补光（fill light，左下方，模拟 ANSYS 双光效果）────────
    vec3 L2 = normalize(vec3(-L1.x, -L1.y * 0.5, -L1.z));
    float diff2 = max(dot(N, L2), 0.0) * 0.35;   // 补光弱一些

    // ── 高光（Blinn-Phong）──────────────────────────────────
    vec3 V = normalize(uViewPos - vFragPos);
    vec3 H = normalize(L1 + V);
    float spec = pow(max(dot(N, H), 0.0), 16.0) * 0.28;

    // ── 合成（高 ambient 是 CAE 软件的关键）─────────────────
    float ambient = 0.68;
    float light   = ambient + diff1 * 0.42 + diff2;

    vec3 col = vColor * light + vec3(spec);
    fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
}
)GLSL";

// ── Picking ───────────────────────────────────────────────────────────────────
const char* ShaderManager::s_pickVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=3) in float aFaceIDf;
uniform mat4 uMVP;
flat out float vFaceIDf;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); vFaceIDf = aFaceIDf; }
)GLSL";

const char* ShaderManager::s_pickFrag = R"GLSL(
#version 330 core
flat in  float vFaceIDf;
out vec4  fragColor;
void main() {
    uint id = uint(vFaceIDf + 0.5);
    fragColor = vec4(float((id >> 16u) & 0xFFu) / 255.0,
                     float((id >>  8u) & 0xFFu) / 255.0,
                     float( id         & 0xFFu) / 255.0, 1.0);
}
)GLSL";

// ── Edge ─────────────────────────────────────────────────────────────────────
const char* ShaderManager::s_edgeVert = R"GLSL(
#version 330 core
layout(location=0) in vec3 aPos;
uniform mat4 uMVP;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); }
)GLSL";

const char* ShaderManager::s_edgeFrag = R"GLSL(
#version 330 core
out vec4 fragColor;
uniform vec3 uEdgeColor;
void main() { fragColor = vec4(uEdgeColor, 1.0); }
)GLSL";

// ── Axes ─────────────────────────────────────────────────────────────────────
const char* ShaderManager::s_axesVert = R"GLSL(
#version 330 core
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aColor;
uniform mat4 uMVP;
out vec3 vColor;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); vColor = aColor; }
)GLSL";

const char* ShaderManager::s_axesFrag = R"GLSL(
#version 330 core
in  vec3 vColor;
out vec4 fragColor;
void main() { fragColor = vec4(vColor, 1.0); }
)GLSL";

// ── Implementation ────────────────────────────────────────────────────────────

ShaderManager::ShaderManager() { for (int i = 0; i < 4; ++i) m_prog[i] = 0; }

bool ShaderManager::Init() {
    m_prog[PHONG] = Compile(s_phongVert, s_phongFrag, "Phong");
    m_prog[PICKING] = Compile(s_pickVert, s_pickFrag, "Picking");
    m_prog[SHADER_EDGE] = Compile(s_edgeVert, s_edgeFrag, "Edge");
    m_prog[AXES] = Compile(s_axesVert, s_axesFrag, "Axes");
    for (int i = 0; i < 4; ++i)
        if (!m_prog[i]) return false;
    return true;
}

void ShaderManager::Destroy() {
    auto* gl = GL(); if (!gl) return;
    for (int i = 0; i < 4; ++i) { gl->glDeleteProgram(m_prog[i]); m_prog[i] = 0; }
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
void ShaderManager::SetUIntArray(int s, const char* n, const unsigned int* data, int count) {
    auto* gl = GL(); if (!gl) return;
    GLint loc = Loc(s, n); if (loc >= 0) gl->glUniform1uiv(loc, count, data);
}
void ShaderManager::SetFloatID(int s, const char* n, unsigned int id) {
    SetFloat(s, n, static_cast<float>(id));
}
void ShaderManager::SetFloatIDArray(int s, const char* n, const unsigned int* ids, int count) {
    std::vector<float> fids(count);
    for (int i = 0; i < count; ++i) fids[i] = static_cast<float>(ids[i]);
    auto* gl = GL(); if (!gl) return;
    GLint loc = Loc(s, n); if (loc >= 0) gl->glUniform1fv(loc, count, fids.data());
}

unsigned int ShaderManager::Compile(const char* vert, const char* frag, const char* label) {
    auto* gl = GL(); if (!gl) return 0;
    auto compileShader = [&](GLenum type, const char* src) -> GLuint {
        GLuint sh = gl->glCreateShader(type);
        gl->glShaderSource(sh, 1, &src, nullptr);
        gl->glCompileShader(sh);
        GLint ok; gl->glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char buf[2048]; gl->glGetShaderInfoLog(sh, sizeof(buf), nullptr, buf);
            qWarning() << "[Shader]" << label << (type == GL_VERTEX_SHADER ? "vert" : "frag") << ":\n" << buf;
            gl->glDeleteShader(sh); return 0u;
        }
        return sh;
        };
    GLuint v = compileShader(GL_VERTEX_SHADER, vert);
    GLuint f = compileShader(GL_FRAGMENT_SHADER, frag);
    if (!v || !f) { gl->glDeleteShader(v); gl->glDeleteShader(f); return 0; }
    GLuint prog = gl->glCreateProgram();
    gl->glAttachShader(prog, v); gl->glAttachShader(prog, f);
    gl->glLinkProgram(prog);
    GLint ok; gl->glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char buf[1024]; gl->glGetProgramInfoLog(prog, sizeof(buf), nullptr, buf);
        qWarning() << "[Shader]" << label << "link:\n" << buf;
        prog = 0;
    }
    gl->glDeleteShader(v); gl->glDeleteShader(f);
    return prog;
}
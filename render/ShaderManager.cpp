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
uniform int        uRenderMode;   // 0=normal, 1=wireframe, 2=clay shaded

out vec3 vColor;
out vec3 vNormal;
out vec3 vFragPos;
flat out float vIsHighlight;

bool IsSelected(uint myID) {
    int offset = int(myID) - uSelMaskMinID;
    if (offset < 0) return false;
    int texIdx = offset / 32;
    int bitIdx = offset % 32;
    if (texIdx >= uSelMaskTexSize) return false;
    uint word = texelFetch(uSelMaskTex, texIdx, 0).r;
    return ((word >> uint(bitIdx)) & 1u) != 0u;
}

void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);
    vFragPos    = vec3(uModel * vec4(aPos, 1.0));
    vNormal     = normalize(mat3(uModel) * aNormal);

    uint  myID  = uint(aFaceIDf + 0.5);
    float hovID = round(uHoverIDf);
    bool  isSel = (uSelMaskTexSize > 0) && IsSelected(myID);
    bool  isHov = (hovID > 0.5 && abs(float(myID) - hovID) < 0.5);

    if (isSel) {
        vColor = vec3(1.0, 0.55, 0.0);
        vIsHighlight = 1.0;
    } else if (isHov) {
        vColor = vec3(0.75, 0.0, 1.0);
        vIsHighlight = 1.0;
    } else if (uRenderMode == 1) {
        vColor = vec3(0.08, 0.08, 0.08);
        vIsHighlight = 0.0;
    } else if (uRenderMode == 2) {
        vColor = vec3(0.72, 0.75, 0.79);
        vIsHighlight = 0.0;
    } else {
        vColor = clamp(aColor, 0.0, 1.0);
        vIsHighlight = 0.0;
    }
}
)GLSL";

const char* ShaderManager::s_phongFrag = R"GLSL(
#version 330 core
in  vec3 vColor;
in  vec3 vNormal;
in  vec3 vFragPos;
flat in float vIsHighlight;

uniform int  uRenderMode;
uniform vec3 uLightDir;
uniform vec3 uViewPos;

out vec4 fragColor;

vec3 SafeNormalize(vec3 v, vec3 fallback) {
    float len2 = dot(v, v);
    if (len2 < 1e-8) return fallback;
    return v * inversesqrt(len2);
}

vec3 AnsysLighting(vec3 baseColor, vec3 N, vec3 V, bool clayMode) {
    vec3 key = SafeNormalize(-uLightDir, vec3(-0.45, 0.62, 0.64));

    vec3 worldUp = vec3(0.0, 1.0, 0.0);
    vec3 screenRight = SafeNormalize(cross(worldUp, V), vec3(1.0, 0.0, 0.0));
    vec3 screenUp = SafeNormalize(cross(V, screenRight), worldUp);

    vec3 fill = SafeNormalize(-screenRight * 0.55 + screenUp * 0.25 + V * 0.35,
                              vec3(0.55, 0.25, 0.55));
    vec3 top = SafeNormalize(screenUp * 0.86 + V * 0.18,
                             vec3(0.0, 1.0, 0.2));

    float keyTerm = smoothstep(-0.20, 1.0, dot(N, key));
    float fillTerm = max(dot(N, fill), 0.0) * 0.28;
    float topTerm = max(dot(N, top), 0.0) * 0.20;
    float hemi = clamp(0.5 + 0.5 * N.y, 0.0, 1.0);

    float ambient = mix(0.54, 0.68, hemi);
    vec3 light = vec3(ambient)
               + vec3(1.00, 0.97, 0.92) * (keyTerm * 0.40)
               + vec3(0.72, 0.82, 1.00) * fillTerm
               + vec3(0.88, 0.94, 1.00) * topTerm;

    vec3 col = baseColor * light;

    vec3 H = SafeNormalize(key + V, V);
    float specPower = clayMode ? 72.0 : 96.0;
    float specStrength = clayMode ? 0.24 : 0.13;
    float spec = pow(max(dot(N, H), 0.0), specPower) * specStrength;
    col += vec3(1.0, 0.96, 0.88) * spec;

    float rim = pow(1.0 - max(dot(N, V), 0.0), 2.6) * 0.16;
    col += baseColor * vec3(0.55, 0.66, 0.86) * rim;

    return clamp(col, 0.0, 1.0);
}

void main() {
    if (vIsHighlight > 0.5) {
        fragColor = vec4(vColor, 1.0);
        return;
    }

    if (uRenderMode == 3) {
        fragColor = vec4(0.08, 0.08, 0.08, 1.0);
        return;
    }

    vec3 N = normalize(vNormal);
    if (!gl_FrontFacing) N = -N;
    vec3 V = SafeNormalize(uViewPos - vFragPos, vec3(0.0, 0.0, 1.0));

    bool clayMode = (uRenderMode == 2);
    vec3 baseColor = clamp(vColor, 0.0, 1.0);
    if (clayMode) {
        baseColor = gl_FrontFacing ? vec3(0.72, 0.75, 0.79)
                                   : vec3(0.12, 0.62, 0.32);
    }

    fragColor = vec4(AnsysLighting(baseColor, N, V, clayMode), 1.0);
}
)GLSL";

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

const char* ShaderManager::s_edgeVert = R"GLSL(
#version 330 core
layout(location=0) in vec3  aPos;
layout(location=1) in float aCompactIDf;
layout(location=2) in float aEdgeTypef;

uniform mat4       uMVP;
uniform usampler1D uEdgeSelTex;
uniform int        uEdgeSelTexSize;
uniform float      uEdgeHoverIDf;
uniform int        uIsEdgeMode;

flat out vec3  vColor;
flat out float vIsSel;

bool IsEdgeSel(uint myID) {
    if (myID < 1u || int(myID) > uEdgeSelTexSize) return false;
    return texelFetch(uEdgeSelTex, int(myID) - 1, 0).r > 0u;
}

void main() {
    gl_Position = uMVP * vec4(aPos, 1.0);

    uint myID = uint(aCompactIDf + 0.5);
    bool isSel = (uEdgeSelTexSize > 0) && IsEdgeSel(myID);
    bool isHov = (uEdgeHoverIDf > 0.5 &&
                  abs(aCompactIDf - uEdgeHoverIDf) < 0.5);
    int et = int(aEdgeTypef + 0.5);

    vIsSel = (isSel || isHov) ? 1.0 : 0.0;

    if (isSel) {
        vColor = vec3(1.0, 0.55, 0.0);
    } else if (isHov) {
        vColor = vec3(0.75, 0.0, 1.0);
    } else if (uIsEdgeMode == 1) {
        if      (et == 0) vColor = vec3(0.95, 0.15, 0.15);
        else if (et == 1) vColor = vec3(0.75, 0.75, 0.78);
        else              vColor = vec3(0.65, 0.82, 0.30);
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
    float depthBias = (vIsSel > 0.5) ? 1e-4 : 0.0;
    gl_FragDepth = clamp(gl_FragCoord.z - depthBias, 0.0, 1.0);
    fragColor = vec4(vColor, 1.0);
}
)GLSL";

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
    gl_FragDepth = clamp(gl_FragCoord.z - 1e-4, 0.0, 1.0);
    fragColor = vec4(float((id>>16u)&0xFFu)/255.0,
                     float((id>> 8u)&0xFFu)/255.0,
                     float( id      &0xFFu)/255.0, 1.0);
}
)GLSL";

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
    float v[3] = { x, y, z };
    gl->glUniform3fv(Loc(s, n), 1, v);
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
    GLint loc = Loc(s, n);
    if (loc >= 0) gl->glUniform1uiv(loc, c, d);
}

void ShaderManager::SetFloatID(int s, const char* n, unsigned int id) {
    SetFloat(s, n, static_cast<float>(id));
}

void ShaderManager::SetFloatIDArray(int s, const char* n, const unsigned int* ids, int count) {
    std::vector<float> fids(count);
    for (int i = 0; i < count; ++i) fids[i] = static_cast<float>(ids[i]);
    auto* gl = GL(); if (!gl) return;
    GLint loc = Loc(s, n);
    if (loc >= 0) gl->glUniform1fv(loc, count, fids.data());
}

unsigned int ShaderManager::Compile(const char* vert, const char* frag, const char* label) {
    auto* gl = GL(); if (!gl) return 0;
    auto compile = [&](GLenum type, const char* src) -> GLuint {
        GLuint sh = gl->glCreateShader(type);
        gl->glShaderSource(sh, 1, &src, nullptr);
        gl->glCompileShader(sh);
        GLint ok;
        gl->glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            char buf[2048];
            gl->glGetShaderInfoLog(sh, sizeof(buf), nullptr, buf);
            qWarning() << "[Shader]" << label
                       << (type == GL_VERTEX_SHADER ? "vert" : "frag") << ":\n" << buf;
            gl->glDeleteShader(sh);
            return 0u;
        }
        return sh;
    };

    GLuint v = compile(GL_VERTEX_SHADER, vert);
    GLuint f = compile(GL_FRAGMENT_SHADER, frag);
    if (!v || !f) {
        gl->glDeleteShader(v);
        gl->glDeleteShader(f);
        return 0;
    }

    GLuint prog = gl->glCreateProgram();
    gl->glAttachShader(prog, v);
    gl->glAttachShader(prog, f);
    gl->glLinkProgram(prog);

    GLint ok;
    gl->glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        char buf[1024];
        gl->glGetProgramInfoLog(prog, sizeof(buf), nullptr, buf);
        qWarning() << "[Shader]" << label << "link:\n" << buf;
        prog = 0;
    }

    gl->glDeleteShader(v);
    gl->glDeleteShader(f);
    return prog;
}

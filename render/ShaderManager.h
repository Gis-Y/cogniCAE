#pragma once

class ShaderManager {
public:
    static const int PHONG = 0;
    static const int PICKING = 1;  // 面 picking
    static const int SHADER_EDGE = 2;  // 边彩色渲染
    static const int AXES = 3;
    static const int EDGE_PICKING = 4;  // 边 picking

    ShaderManager();

    bool Init();
    void Destroy();
    void Use(int s);

    void SetMat4(int s, const char* name, const float* m);
    void SetMat3(int s, const char* name, const float* m);
    void SetVec3(int s, const char* name, float x, float y, float z);
    void SetFloat(int s, const char* name, float v);
    void SetUInt(int s, const char* name, unsigned int v);
    void SetInt(int s, const char* name, int v);
    void SetUIntArray(int s, const char* name, const unsigned int* data, int count);

    void SetFloatID(int s, const char* name, unsigned int id);
    void SetFloatIDArray(int s, const char* name, const unsigned int* ids, int count);

    unsigned int GetProg(int s) const;

private:
    int          Loc(int s, const char* name);
    unsigned int Compile(const char* vertSrc, const char* fragSrc, const char* label);

    unsigned int m_prog[5];  // 5 个 shader

    static const char* s_phongVert;
    static const char* s_phongFrag;
    static const char* s_pickVert;
    static const char* s_pickFrag;
    static const char* s_edgeVert;
    static const char* s_edgeFrag;
    static const char* s_axesVert;
    static const char* s_axesFrag;
    static const char* s_edgePickVert;
    static const char* s_edgePickFrag;
};
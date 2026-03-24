#pragma once

// OCC 定义了 Handle(X) 宏，任何名为 Handle 的方法都会被展开 → 改名为 GetProg
// 所有 GL 类型全部限制在 .cpp 里，头文件零 GL 依赖

class ShaderManager {
public:
    static const int PHONG = 0;
    static const int PICKING = 1;
    static const int SHADER_EDGE = 2;
    static const int AXES = 3;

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
    void SetUIntArray(int s, const char* name,
        const unsigned int* data, int count);

    // float 编码 ID 辅助（避免 uint 顶点属性的驱动兼容问题）
    void SetFloatID(int s, const char* name, unsigned int id);
    void SetFloatIDArray(int s, const char* name,
        const unsigned int* ids, int count);

    unsigned int GetProg(int s) const;  // 原名 Handle，因 OCC 宏冲突改名

private:
    int          Loc(int s, const char* name);
    unsigned int Compile(const char* vertSrc, const char* fragSrc,
        const char* label);

    unsigned int m_prog[4];  // 字面量 4，不用常量避免解析歧义

    static const char* s_phongVert;
    static const char* s_phongFrag;
    static const char* s_pickVert;
    static const char* s_pickFrag;
    static const char* s_edgeVert;
    static const char* s_edgeFrag;
    static const char* s_axesVert;
    static const char* s_axesFrag;
};
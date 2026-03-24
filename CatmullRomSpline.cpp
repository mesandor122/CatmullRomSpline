#include "framework.h"

const int screenWidth = 600;
const int screenHeight = 600;

const float worldMinX = 0.0f;
const float worldMaxX = 50.0f;
const float worldMinY = 0.0f;
const float worldMaxY = 50.0f;

const float g = 5.0f;

const int SPLINE_SEGMENTS = 100;

const char* vertexSource = R"(
    #version 330
    precision highp float;
    layout(location = 0) in vec2 cP;
    uniform mat4 MVP;
    void main() {
        gl_Position = MVP * vec4(cP, 0, 1);
    }
)";

const char* fragmentSource = R"(
    #version 330
    precision highp float;
    uniform vec3 color;
    out vec4 fragmentColor;
    void main() {
        fragmentColor = vec4(color, 1);
    }
)";

class BouncingBallApp : public glApp {
    Geometry<vec2>* controlGeom;
    Geometry<vec2>* borderGeom;
    Geometry<vec2>* ballGeom;

    GPUProgram* gpuProgram;

    std::vector<vec2> controlPoints;
    std::vector<vec2> borderPoints;

    struct Ball {
        bool active;
        vec2 pos;
        vec2 vel;
    };
    std::vector<Ball> balls;
    float ballRadius = 1.0f;

    bool draggingRight = false;
    vec2 slingshotEnd_world;
    vec2 slingshotStart_world;

    int draggedControl = -1;
    const float pickRadius = 0.6f;

public:
    BouncingBallApp() : glApp("Bouncing Ball in Spline Region") {}

    vec2 screenToWorld(vec2 scr) {
        float x = worldMinX + (worldMaxX - worldMinX) * (scr.x / (float)screenWidth);
        float y = worldMaxY - (worldMaxY - worldMinY) * (scr.y / (float)screenHeight);
        return vec2(x, y);
    }

    mat4 createOrtho50() {
        float l = worldMinX, r = worldMaxX;
        float b = worldMinY, t = worldMaxY;

        mat4 m(1.0f);
        m[0][0] = 2.0f / (r - l);
        m[1][1] = 2.0f / (t - b);
        m[2][2] = -1.0f;
        m[3][0] = -(r + l) / (r - l);
        m[3][1] = -(t + b) / (t - b);
        return m;
    }

    vec2 catmullRom(const vec2& P0, const vec2& P1, const vec2& P2, const vec2& P3, float t) {
        float t2 = t * t;
        float t3 = t2 * t;
        return 0.5f * (
            (2.0f * P1) +
            (-P0 + P2) * t +
            (2.0f * P0 - 5.0f * P1 + 4.0f * P2 - P3) * t2 +
            (-P0 + 3.0f * P1 - 3.0f * P2 + P3) * t3
            );
    }

    void updateSpline() {
        borderPoints.clear();

        int n = (int)controlPoints.size();
        if (n < 3) {
            borderGeom->Vtx().clear();
            return;
        }

        std::vector<vec2> Pext(n + 3);
        Pext[0] = controlPoints[n - 1];
        for (int i = 0; i < n; i++) {
            Pext[i + 1] = controlPoints[i];
        }
        Pext[n + 1] = controlPoints[0];
        Pext[n + 2] = controlPoints[1];

        std::vector<float> Text(n + 3);
        Text[0] = 0.0f;
        for (int i = 1; i < n + 3; i++) {
            Text[i] = Text[i - 1] + length(Pext[i] - Pext[i - 1]);
        }

        float tStart = Text[1];
        float tEnd = Text[n + 1];
        float total = tEnd - tStart;

        for (int k = 0; k < SPLINE_SEGMENTS; k++) {
            float s = tStart + (k / (float)SPLINE_SEGMENTS) * total;

            int i = 1;
            while (i < n + 1 && !(Text[i] <= s && s <= Text[i + 1])) i++;
            if (i >= n + 1) i = n;

            vec2 P0 = Pext[i - 1];
            vec2 P1 = Pext[i];
            vec2 P2 = Pext[i + 1];
            vec2 P3 = Pext[i + 2];

            float t0 = Text[i - 1];
            float t1 = Text[i];
            float t2 = Text[i + 1];
            float t3 = Text[i + 2];

            float eps = 1e-6f;
            float t10 = t1 - t0; if (fabs(t10) < eps) t10 = eps;
            float t21 = t2 - t1; if (fabs(t21) < eps) t21 = eps;
            float t32 = t3 - t2; if (fabs(t32) < eps) t32 = eps;
            float t20 = t2 - t0; if (fabs(t20) < eps) t20 = eps;
            float t31 = t3 - t1; if (fabs(t31) < eps) t31 = eps;

            vec2 A1 = (t1 - s) / t10 * P0 + (s - t0) / t10 * P1;
            vec2 A2 = (t2 - s) / t21 * P1 + (s - t1) / t21 * P2;
            vec2 A3 = (t3 - s) / t32 * P2 + (s - t2) / t32 * P3;

            vec2 B1 = (t2 - s) / t20 * A1 + (s - t0) / t20 * A2;
            vec2 B2 = (t3 - s) / t31 * A2 + (s - t1) / t31 * A3;

            vec2 C = (t2 - s) / t21 * B1 + (s - t1) / t21 * B2;

            borderPoints.push_back(C);
        }

        borderPoints.push_back(borderPoints[0]);

        borderGeom->Vtx() = borderPoints;
        borderGeom->updateGPU();
    }

    void createBallGeom() {
        const int N = 40;
        ballGeom->Vtx().clear();
        ballGeom->Vtx().push_back(vec2(0, 0));
        for (int i = 0; i <= N; i++) {
            float ang = 2.0f * M_PI * i / N;
            ballGeom->Vtx().push_back(vec2(cosf(ang), sinf(ang)) * ballRadius);
        }
        ballGeom->updateGPU();
    }

    bool findCollisionInInterval(const vec2& x0, const vec2& v0, float dt,
        float& out_tcol, vec2& out_normal) {
        if (borderPoints.size() < 2) return false;

        bool found = false;
        float bestT = dt + 1.0f;
        vec2  bestN(0, 0);
        const float EPS = 1e-6f;

        for (size_t i = 0; i + 1 < borderPoints.size(); i++) {
            vec2 A = borderPoints[i];
            vec2 B = borderPoints[i + 1];
            vec2 d = B - A;

            if (fabs(d.x) > EPS) {
                float C0 = A.y + (x0.x - A.x) * d.y / d.x;
                float C1 = (v0.x * d.y / d.x);
                float a = -0.5f * g;
                float b = v0.y - C1;
                float c = x0.y - C0;

                float D = b * b - 4 * a * c;
                if (D < 0) continue;
                float sqrtD = sqrtf(D);

                for (int r = 0; r < 2; r++) {
                    float t = (-b + (r == 0 ? -sqrtD : +sqrtD)) / (2 * a);
                    if (t < -1e-5f || t > dt + 1e-5f) continue;

                    float u = (x0.x + v0.x * t - A.x) / d.x;
                    if (u < -1e-4f || u > 1.0f + 1e-4f) continue;

                    if (t < bestT) {
                        bestT = t;
                        vec2 tangent = normalize(d);
                        vec2 normal = vec2(-tangent.y, tangent.x);
                        bestN = normal;
                        found = true;
                    }
                }
            }
            else {
                if (fabs(v0.x) < EPS) continue;

                float t = (A.x - x0.x) / v0.x;
                if (t < -1e-5f || t > dt + 1e-5f) continue;

                float y = x0.y + v0.y * t - 0.5f * g * t * t;
                if (fabs(d.y) < EPS) continue;
                float u = (y - A.y) / d.y;
                if (u < -1e-4f || u > 1.0f + 1e-4f) continue;

                if (t < bestT) {
                    bestT = t;
                    vec2 tangent = normalize(d);
                    vec2 normal = vec2(-tangent.y, tangent.x);
                    bestN = normal;
                    found = true;
                }
            }
        }

        if (found) {
            out_tcol = bestT;
            out_normal = normalize(bestN);
        }
        return found;
    }

    void onInitialization() override {
        controlGeom = new Geometry<vec2>;
        borderGeom = new Geometry<vec2>;
        ballGeom = new Geometry<vec2>;
        createBallGeom();

        gpuProgram = new GPUProgram(vertexSource, fragmentSource);
    }

    void onMousePressed(MouseButton but, int pX, int pY) override {
        vec2 world = screenToWorld(vec2(pX, pY));

        if (but == MOUSE_LEFT) {
            draggedControl = -1;
            for (int i = 0; i < (int)controlPoints.size(); i++) {
                if (length(controlPoints[i] - world) < pickRadius) {
                    draggedControl = i;
                    break;
                }
            }

            if (draggedControl == -1) {
                controlPoints.push_back(world);
                controlGeom->Vtx() = controlPoints;
                controlGeom->updateGPU();
                updateSpline();
                refreshScreen();
            }

        }
        else if (but == MOUSE_RIGHT) {
            draggingRight = true;
            slingshotEnd_world = world;
        }
    }

    void onMouseReleased(MouseButton but, int pX, int pY) override {
        if (but == MOUSE_LEFT) {
            draggedControl = -1;
        }
        else if (but == MOUSE_RIGHT && draggingRight) {
            draggingRight = false;
            slingshotStart_world = screenToWorld(vec2(pX, pY));

            Ball b;
            b.active = true;
            b.pos = slingshotStart_world;
            b.vel = slingshotEnd_world - slingshotStart_world;
            balls.push_back(b);

            refreshScreen();
        }
    }

    void onMouseMotion(int pX, int pY) override {
        if (draggedControl != -1) {
            vec2 world = screenToWorld(vec2(pX, pY));
            controlPoints[draggedControl] = world;
            controlGeom->Vtx() = controlPoints;
            controlGeom->updateGPU();
            updateSpline();
            refreshScreen();
        }
    }

    void onTimeElapsed(float startTime, float endTime) override {
        if (balls.empty()) return;

        for (Ball& b : balls) {
            if (!b.active) continue;

            float tCur = startTime;
            const float EPS = 1e-5f;

            while (tCur < endTime - EPS) {
                float dt = endTime - tCur;

                if (length(b.vel) < 0.02f) {
                    b.active = false;
                    break;
                }

                float tcol;
                vec2  n;
                bool hit = findCollisionInInterval(b.pos, b.vel, dt, tcol, n);

                if (!hit) {
                    b.pos.x = b.pos.x + b.vel.x * dt;
                    b.pos.y = b.pos.y + b.vel.y * dt - 0.5f * g * dt * dt;
                    b.vel.y = b.vel.y - g * dt;
                    tCur = endTime;
                }
                else {
                    if (tcol < 1e-4f) {
                        b.pos += normalize(n) * 0.01f;
                        tCur += 1e-4f;
                        continue;
                    }

                    b.pos.x = b.pos.x + b.vel.x * tcol;
                    b.pos.y = b.pos.y + b.vel.y * tcol - 0.5f * g * tcol * tcol;
                    b.vel.y = b.vel.y - g * tcol;

                    if (dot(b.vel, n) > 0) n = -n;

                    float vn = dot(b.vel, n);
                    b.vel = b.vel - 2.0f * vn * n;

                    b.pos += n * 0.01f;

                    tCur += tcol;
                }
            }
        }

        refreshScreen();
    }

    void onDisplay() override {
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);

        mat4 MVP = createOrtho50();
        gpuProgram->Use();
        gpuProgram->setUniform(MVP, "MVP");

        if (borderPoints.size() > 1) {
            glLineWidth(3.0f);
            borderGeom->Draw(gpuProgram, GL_LINE_STRIP, vec3(1, 1, 0));
        }

        if (!controlPoints.empty()) {
            glPointSize(10.0f);
            controlGeom->Draw(gpuProgram, GL_POINTS, vec3(1, 0, 0));
        }

        for (const Ball& b : balls) {
            if (!b.active) continue;
            mat4 M = createOrtho50();
            M = M * translate(mat4(1.0f), vec3(b.pos.x, b.pos.y, 0));
            gpuProgram->setUniform(M, "MVP");
            ballGeom->Draw(gpuProgram, GL_TRIANGLE_FAN, vec3(0, 0, 1));
        }
    }

    ~BouncingBallApp() {
        delete gpuProgram;
        delete controlGeom;
        delete borderGeom;
        delete ballGeom;
    }
};

BouncingBallApp app;

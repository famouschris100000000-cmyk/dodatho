// rocket_league.cpp
// A simplified Rocket League–style game in C++ using raylib.
//
// Controls (Player 1 - Blue car):
//   W / S         : accelerate / reverse
//   A / D         : steer left / right
//   Space         : jump (can double-jump)
//   Left Shift    : boost (consumes fuel, refills slowly)
//   R             : reset positions
//   Esc           : quit
//
// Build (Linux/macOS, with raylib installed):
//   g++ rocket_league.cpp -o rocket_league -lraylib -lm -lpthread -ldl -lrt -lX11
//
// Build (Windows MinGW, with raylib installed):
//   g++ rocket_league.cpp -o rocket_league.exe -lraylib -lopengl32 -lgdi32 -lwinmm
//
// Get raylib here: https://www.raylib.com/

#include "raylib.h"
#include "raymath.h"
#include <cmath>
#include <cstdio>
#include <string>

// ---------- Arena constants ----------
constexpr float ARENA_WIDTH  = 60.0f;   // X
constexpr float ARENA_LENGTH = 100.0f;  // Z
constexpr float ARENA_HEIGHT = 25.0f;   // Y (ceiling)
constexpr float WALL_THICK   = 1.0f;
constexpr float GOAL_WIDTH   = 18.0f;
constexpr float GOAL_HEIGHT  = 8.0f;

// ---------- Physics constants ----------
constexpr float GRAVITY            = 30.0f;
constexpr float BALL_RADIUS        = 1.6f;
constexpr float BALL_RESTITUTION   = 0.65f;
constexpr float BALL_FRICTION      = 0.985f;   // ground roll friction
constexpr float BALL_AIR_DRAG      = 0.998f;

constexpr float CAR_LENGTH = 3.4f;
constexpr float CAR_WIDTH  = 1.8f;
constexpr float CAR_HEIGHT = 1.0f;

constexpr float CAR_ACCEL       = 28.0f;
constexpr float CAR_BOOST_ACCEL = 65.0f;
constexpr float CAR_REVERSE     = 16.0f;
constexpr float CAR_MAX_SPEED   = 30.0f;
constexpr float CAR_BOOST_SPEED = 50.0f;
constexpr float CAR_TURN_RATE   = 2.4f;     // rad/s at full speed influence
constexpr float CAR_DRAG        = 1.6f;     // ground drag (linear)
constexpr float CAR_AIR_DRAG    = 0.4f;
constexpr float JUMP_VELOCITY   = 13.0f;
constexpr float MAX_BOOST       = 100.0f;
constexpr float BOOST_USE_RATE  = 35.0f;    // per second
constexpr float BOOST_REGEN     = 8.0f;     // per second

// ---------- Helpers ----------
static float Clamp(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

struct Car {
    Vector3 pos;
    Vector3 vel;
    float yaw;          // heading on XZ plane (radians)
    bool onGround;
    int jumpsLeft;
    float boost;
    Color color;
    int score;

    Vector3 forward() const {
        return { sinf(yaw), 0.0f, cosf(yaw) };
    }
};

struct Ball {
    Vector3 pos;
    Vector3 vel;
};

// ---------- Collision helpers ----------

// Treat the car as an axis-aligned-ish box for ball collision (approximation).
// We rotate the ball's relative position into the car's local frame.
static bool ResolveCarBallCollision(Car& car, Ball& ball) {
    Vector3 rel = Vector3Subtract(ball.pos, car.pos);

    float cs = cosf(-car.yaw);
    float sn = sinf(-car.yaw);
    Vector3 local = {
        rel.x * cs - rel.z * sn,
        rel.y,
        rel.x * sn + rel.z * cs
    };

    float hx = CAR_WIDTH  * 0.5f;
    float hy = CAR_HEIGHT * 0.5f;
    float hz = CAR_LENGTH * 0.5f;

    // Closest point on box to ball center
    Vector3 closest = {
        Clamp(local.x, -hx, hx),
        Clamp(local.y, -hy, hy),
        Clamp(local.z, -hz, hz)
    };

    Vector3 diff = Vector3Subtract(local, closest);
    float distSq = Vector3LengthSqr(diff);
    if (distSq >= BALL_RADIUS * BALL_RADIUS) return false;

    float dist = sqrtf(distSq);
    Vector3 n_local;
    if (dist > 0.0001f) {
        n_local = Vector3Scale(diff, 1.0f / dist);
    } else {
        n_local = { 0.0f, 1.0f, 0.0f }; // ball center inside box; push up
        dist = 0.0f;
    }

    // Rotate normal back to world space
    float cs2 = cosf(car.yaw);
    float sn2 = sinf(car.yaw);
    Vector3 n_world = {
        n_local.x * cs2 - n_local.z * sn2,
        n_local.y,
        n_local.x * sn2 + n_local.z * cs2
    };

    // Push ball out of the car
    float penetration = BALL_RADIUS - dist;
    ball.pos = Vector3Add(ball.pos, Vector3Scale(n_world, penetration + 0.01f));

    // Compute relative velocity along normal and bounce
    Vector3 relVel = Vector3Subtract(ball.vel, car.vel);
    float vn = Vector3DotProduct(relVel, n_world);
    if (vn < 0.0f) {
        // Coefficient of restitution-like response, plus a kick from the car's speed
        float carSpeed = Vector3Length(car.vel);
        float kick = 8.0f + carSpeed * 0.6f;
        Vector3 impulse = Vector3Scale(n_world, -vn * 1.6f + kick);
        ball.vel = Vector3Add(ball.vel, impulse);
    }
    return true;
}

// ---------- Game state ----------
struct Game {
    Car player;
    Car ai;
    Ball ball;
    float resetTimer; // small delay after a goal
    bool justScored;
    std::string scoreMsg;
};

static void ResetPositions(Game& g, bool fullReset = false) {
    g.player.pos = { -8.0f, CAR_HEIGHT * 0.5f,  -25.0f };
    g.player.vel = { 0.0f, 0.0f, 0.0f };
    g.player.yaw = 0.0f;
    g.player.onGround = true;
    g.player.jumpsLeft = 2;
    g.player.boost = MAX_BOOST * 0.5f;

    g.ai.pos = { 8.0f, CAR_HEIGHT * 0.5f, 25.0f };
    g.ai.vel = { 0.0f, 0.0f, 0.0f };
    g.ai.yaw = (float)PI;
    g.ai.onGround = true;
    g.ai.jumpsLeft = 2;
    g.ai.boost = MAX_BOOST * 0.5f;

    g.ball.pos = { 0.0f, BALL_RADIUS, 0.0f };
    g.ball.vel = { 0.0f, 0.0f, 0.0f };

    if (fullReset) {
        g.player.score = 0;
        g.ai.score = 0;
    }
    g.resetTimer = 0.0f;
    g.justScored = false;
    g.scoreMsg.clear();
}

static void InitGame(Game& g) {
    g.player.color = (Color){ 80, 160, 255, 255 };
    g.ai.color     = (Color){ 255, 110, 90, 255 };
    g.player.score = 0;
    g.ai.score = 0;
    ResetPositions(g, true);
}

// ---------- Update ----------
static void UpdateCar(Car& c, float dt, float throttle, float steer, bool jumpPressed, bool boostHeld) {
    // Boost mechanics
    bool boosting = boostHeld && c.boost > 0.0f && throttle > 0.0f;
    if (boosting) {
        c.boost -= BOOST_USE_RATE * dt;
        if (c.boost < 0.0f) c.boost = 0.0f;
    } else {
        c.boost += BOOST_REGEN * dt;
        if (c.boost > MAX_BOOST) c.boost = MAX_BOOST;
    }

    // Steering scales with horizontal speed
    Vector3 fwd = c.forward();
    float horizSpeed = sqrtf(c.vel.x * c.vel.x + c.vel.z * c.vel.z);
    float steerScale = Clamp(horizSpeed / 8.0f, 0.0f, 1.0f);
    if (c.onGround) {
        c.yaw += steer * CAR_TURN_RATE * steerScale * dt;
    } else {
        c.yaw += steer * CAR_TURN_RATE * 0.6f * dt;
    }
    fwd = c.forward();

    // Acceleration along forward
    if (c.onGround) {
        float accel = 0.0f;
        if (throttle > 0.0f) {
            accel = boosting ? CAR_BOOST_ACCEL : CAR_ACCEL;
        } else if (throttle < 0.0f) {
            accel = -CAR_REVERSE;
        }
        c.vel.x += fwd.x * accel * dt;
        c.vel.z += fwd.z * accel * dt;

        // Lateral friction (kill sideways slide)
        Vector3 right = { fwd.z, 0.0f, -fwd.x };
        float lat = c.vel.x * right.x + c.vel.z * right.z;
        float latLoss = lat * (1.0f - expf(-6.0f * dt));
        c.vel.x -= right.x * latLoss;
        c.vel.z -= right.z * latLoss;

        // Linear drag
        float drag = expf(-CAR_DRAG * dt);
        c.vel.x *= drag;
        c.vel.z *= drag;
    } else {
        // Air drag
        float drag = expf(-CAR_AIR_DRAG * dt);
        c.vel.x *= drag;
        c.vel.z *= drag;
    }

    // Cap horizontal speed
    horizSpeed = sqrtf(c.vel.x * c.vel.x + c.vel.z * c.vel.z);
    float maxSpd = boosting ? CAR_BOOST_SPEED : CAR_MAX_SPEED;
    if (horizSpeed > maxSpd) {
        float s = maxSpd / horizSpeed;
        c.vel.x *= s;
        c.vel.z *= s;
    }

    // Jump
    if (jumpPressed && c.jumpsLeft > 0) {
        c.vel.y = JUMP_VELOCITY;
        c.jumpsLeft--;
        c.onGround = false;
    }

    // Gravity
    c.vel.y -= GRAVITY * dt;

    // Integrate
    c.pos = Vector3Add(c.pos, Vector3Scale(c.vel, dt));

    // Ground collision
    float groundY = CAR_HEIGHT * 0.5f;
    if (c.pos.y <= groundY) {
        c.pos.y = groundY;
        if (c.vel.y < 0.0f) c.vel.y = 0.0f;
        c.onGround = true;
        c.jumpsLeft = 2;
    } else {
        c.onGround = false;
    }

    // Ceiling
    float ceilingY = ARENA_HEIGHT - CAR_HEIGHT * 0.5f;
    if (c.pos.y > ceilingY) {
        c.pos.y = ceilingY;
        if (c.vel.y > 0.0f) c.vel.y = 0.0f;
    }

    // Walls (X)
    float xLimit = ARENA_WIDTH * 0.5f - CAR_WIDTH * 0.5f;
    if (c.pos.x >  xLimit) { c.pos.x =  xLimit; if (c.vel.x > 0) c.vel.x = -c.vel.x * 0.3f; }
    if (c.pos.x < -xLimit) { c.pos.x = -xLimit; if (c.vel.x < 0) c.vel.x = -c.vel.x * 0.3f; }

    // Walls (Z) — but allow passing through goal opening
    float zLimit = ARENA_LENGTH * 0.5f - CAR_LENGTH * 0.5f;
    bool inGoalGap = (fabsf(c.pos.x) < GOAL_WIDTH * 0.5f - CAR_WIDTH * 0.5f) &&
                     (c.pos.y < GOAL_HEIGHT - CAR_HEIGHT * 0.5f);
    if (!inGoalGap) {
        if (c.pos.z >  zLimit) { c.pos.z =  zLimit; if (c.vel.z > 0) c.vel.z = -c.vel.z * 0.3f; }
        if (c.pos.z < -zLimit) { c.pos.z = -zLimit; if (c.vel.z < 0) c.vel.z = -c.vel.z * 0.3f; }
    } else {
        // Hard backstop deep in the goal so the car doesn't fly forever
        float backstop = ARENA_LENGTH * 0.5f + 8.0f;
        if (c.pos.z >  backstop) { c.pos.z =  backstop; c.vel.z = 0; }
        if (c.pos.z < -backstop) { c.pos.z = -backstop; c.vel.z = 0; }
    }
}

static void UpdateBall(Ball& b, float dt) {
    // Gravity
    b.vel.y -= GRAVITY * dt;

    // Integrate
    b.pos = Vector3Add(b.pos, Vector3Scale(b.vel, dt));

    // Ground
    if (b.pos.y - BALL_RADIUS <= 0.0f) {
        b.pos.y = BALL_RADIUS;
        if (b.vel.y < 0.0f) b.vel.y = -b.vel.y * BALL_RESTITUTION;
        // Roll friction
        b.vel.x *= BALL_FRICTION;
        b.vel.z *= BALL_FRICTION;
        if (fabsf(b.vel.y) < 0.5f) b.vel.y = 0.0f;
    } else {
        // Air drag
        b.vel.x *= BALL_AIR_DRAG;
        b.vel.y *= BALL_AIR_DRAG;
        b.vel.z *= BALL_AIR_DRAG;
    }

    // Ceiling
    float ceil = ARENA_HEIGHT - BALL_RADIUS;
    if (b.pos.y > ceil) {
        b.pos.y = ceil;
        if (b.vel.y > 0.0f) b.vel.y = -b.vel.y * BALL_RESTITUTION;
    }

    // Side walls (X)
    float xLimit = ARENA_WIDTH * 0.5f - BALL_RADIUS;
    if (b.pos.x > xLimit)  { b.pos.x = xLimit;  if (b.vel.x > 0) b.vel.x = -b.vel.x * BALL_RESTITUTION; }
    if (b.pos.x < -xLimit) { b.pos.x = -xLimit; if (b.vel.x < 0) b.vel.x = -b.vel.x * BALL_RESTITUTION; }

    // End walls (Z) — but only outside the goal opening
    float zLimit = ARENA_LENGTH * 0.5f - BALL_RADIUS;
    bool inGoalOpening = (fabsf(b.pos.x) < GOAL_WIDTH * 0.5f - BALL_RADIUS) &&
                         (b.pos.y < GOAL_HEIGHT - BALL_RADIUS);
    if (!inGoalOpening) {
        if (b.pos.z > zLimit)  { b.pos.z = zLimit;  if (b.vel.z > 0) b.vel.z = -b.vel.z * BALL_RESTITUTION; }
        if (b.pos.z < -zLimit) { b.pos.z = -zLimit; if (b.vel.z < 0) b.vel.z = -b.vel.z * BALL_RESTITUTION; }
    }
}

// ---------- Simple AI ----------
// AI tries to position itself between its goal and the ball, then drive into the ball
// toward the player goal.
static void UpdateAI(Game& g, float dt) {
    Car& a = g.ai;
    const Ball& b = g.ball;

    // AI defends -Z goal? No — convention here:
    //   Player scores by putting ball into +Z goal (far end).
    //   AI scores by putting ball into -Z goal (near end).
    // So AI's own goal is at +Z; AI wants to push ball toward -Z.
    Vector3 ownGoal    = { 0.0f, 0.0f,  ARENA_LENGTH * 0.5f };
    Vector3 enemyGoal  = { 0.0f, 0.0f, -ARENA_LENGTH * 0.5f };

    // Hit point: position behind the ball relative to the enemy goal
    Vector3 toEnemy = Vector3Subtract(enemyGoal, b.pos);
    toEnemy.y = 0.0f;
    float len = Vector3Length(toEnemy);
    Vector3 dir = (len > 0.001f) ? Vector3Scale(toEnemy, 1.0f / len) : (Vector3){ 0,0,-1 };

    // Approach point: 4 units on the far side of the ball (away from enemy goal)
    Vector3 target = Vector3Subtract(b.pos, Vector3Scale(dir, 4.0f));

    // If AI is between ball and enemy goal already, just charge the ball
    Vector3 toBall = Vector3Subtract(b.pos, a.pos);
    toBall.y = 0.0f;
    float distToBall = Vector3Length(toBall);

    // Defensive override: if ball is close to AI's own goal and AI is far, race back.
    Vector3 ballToOwn = Vector3Subtract(ownGoal, b.pos);
    float ballToOwnDist = Vector3Length((Vector3){ ballToOwn.x, 0, ballToOwn.z });
    if (ballToOwnDist < 35.0f && a.pos.z < b.pos.z) {
        target = (Vector3){ b.pos.x * 0.5f, 0, ARENA_LENGTH * 0.45f };
    }

    // Steering
    Vector3 toTarget = Vector3Subtract(target, a.pos);
    toTarget.y = 0.0f;
    float targetYaw = atan2f(toTarget.x, toTarget.z);

    // Compute shortest angular delta
    float delta = targetYaw - a.yaw;
    while (delta >  PI) delta -= 2.0f * (float)PI;
    while (delta < -PI) delta += 2.0f * (float)PI;

    float steer = Clamp(delta * 1.5f, -1.0f, 1.0f);
    float throttle = 1.0f;

    // If we need to turn sharply, slow down
    if (fabsf(delta) > 1.6f) throttle = 0.4f;

    // Boost when far, ball-aligned, and have boost
    bool boost = (a.boost > 25.0f) && (fabsf(delta) < 0.5f) && (distToBall > 8.0f);

    // Jump if ball is airborne and close
    bool jump = false;
    if (a.onGround && b.pos.y > 3.0f && distToBall < 4.0f && fabsf(delta) < 0.6f) {
        jump = true;
    }

    UpdateCar(a, dt, throttle, steer, jump, boost);
}

// ---------- Drawing ----------
static void DrawCar(const Car& c) {
    // Build a transform for an oriented cuboid via DrawCubeV with rotation:
    // raylib doesn't have an orientation primitive, so we use rlgl-free trick:
    // draw an unrotated box but offset by yaw via manually drawn vertices.
    // Simpler: draw two boxes — body and a smaller "windshield" — using
    // four corners computed in world space.

    Vector3 fwd   = c.forward();
    Vector3 right = { fwd.z, 0.0f, -fwd.x };

    float hl = CAR_LENGTH * 0.5f;
    float hw = CAR_WIDTH  * 0.5f;
    float hh = CAR_HEIGHT * 0.5f;

    // Body corners (8)
    Vector3 corners[8];
    int idx = 0;
    for (int sy = -1; sy <= 1; sy += 2) {
        for (int sf = -1; sf <= 1; sf += 2) {
            for (int sr = -1; sr <= 1; sr += 2) {
                corners[idx++] = {
                    c.pos.x + fwd.x * (sf * hl) + right.x * (sr * hw),
                    c.pos.y + sy * hh,
                    c.pos.z + fwd.z * (sf * hl) + right.z * (sr * hw)
                };
            }
        }
    }
    // Index layout: [sy=-1, sf=-1, sr=-1], [sy=-1, sf=-1, sr=1], ...
    // Lower face (sy=-1): 0,1,3,2 ; Upper face (sy=+1): 4,5,7,6
    // Side edges connect i to i+4

    auto Quad = [&](int a, int b, int d, int e, Color col) {
        DrawTriangle3D(corners[a], corners[b], corners[d], col);
        DrawTriangle3D(corners[a], corners[d], corners[e], col);
        DrawTriangle3D(corners[d], corners[b], corners[a], col);
        DrawTriangle3D(corners[e], corners[d], corners[a], col);
    };

    Color body = c.color;
    Color dark = (Color){
        (unsigned char)(body.r * 0.55f),
        (unsigned char)(body.g * 0.55f),
        (unsigned char)(body.b * 0.55f),
        255
    };

    // Bottom
    Quad(0, 1, 3, 2, dark);
    // Top
    Quad(4, 6, 7, 5, body);
    // Front (sf = +1): corners with sf=+1 -> indices 2,3,6,7
    Quad(2, 3, 7, 6, body);
    // Back  (sf = -1): 0,1,5,4
    Quad(0, 4, 5, 1, dark);
    // Left  (sr = -1): 0,2,6,4
    Quad(0, 2, 6, 4, body);
    // Right (sr = +1): 1,3,7,5
    Quad(1, 5, 7, 3, body);

    // A little "cockpit" cube on top
    Vector3 cockpit = {
        c.pos.x + fwd.x * 0.2f,
        c.pos.y + hh + 0.4f,
        c.pos.z + fwd.z * 0.2f
    };
    DrawCube(cockpit, CAR_WIDTH * 0.7f, 0.7f, CAR_LENGTH * 0.45f, (Color){ 30, 30, 50, 255 });
}

static void DrawArena() {
    // Floor
    DrawPlane({ 0, 0, 0 }, { ARENA_WIDTH, ARENA_LENGTH }, (Color){ 40, 45, 55, 255 });

    // Center circle
    DrawCircle3D({ 0, 0.02f, 0 }, 8.0f, { 1, 0, 0 }, 90.0f, (Color){ 200, 200, 220, 255 });
    DrawLine3D({ -ARENA_WIDTH * 0.5f, 0.02f, 0 }, { ARENA_WIDTH * 0.5f, 0.02f, 0 }, (Color){ 200, 200, 220, 255 });

    // Side walls (X)
    Color wallCol = (Color){ 70, 75, 90, 255 };
    DrawCube({  ARENA_WIDTH * 0.5f, ARENA_HEIGHT * 0.5f, 0 }, WALL_THICK, ARENA_HEIGHT, ARENA_LENGTH, wallCol);
    DrawCube({ -ARENA_WIDTH * 0.5f, ARENA_HEIGHT * 0.5f, 0 }, WALL_THICK, ARENA_HEIGHT, ARENA_LENGTH, wallCol);

    // End walls (Z) split around goal openings
    float endZp =  ARENA_LENGTH * 0.5f;
    float endZn = -ARENA_LENGTH * 0.5f;
    float sideW = (ARENA_WIDTH - GOAL_WIDTH) * 0.5f;

    // +Z end (left-of-goal, right-of-goal, top-of-goal)
    DrawCube({ -(GOAL_WIDTH * 0.5f + sideW * 0.5f), ARENA_HEIGHT * 0.5f, endZp }, sideW, ARENA_HEIGHT, WALL_THICK, wallCol);
    DrawCube({  (GOAL_WIDTH * 0.5f + sideW * 0.5f), ARENA_HEIGHT * 0.5f, endZp }, sideW, ARENA_HEIGHT, WALL_THICK, wallCol);
    DrawCube({ 0, GOAL_HEIGHT + (ARENA_HEIGHT - GOAL_HEIGHT) * 0.5f, endZp }, GOAL_WIDTH, ARENA_HEIGHT - GOAL_HEIGHT, WALL_THICK, wallCol);

    // -Z end
    DrawCube({ -(GOAL_WIDTH * 0.5f + sideW * 0.5f), ARENA_HEIGHT * 0.5f, endZn }, sideW, ARENA_HEIGHT, WALL_THICK, wallCol);
    DrawCube({  (GOAL_WIDTH * 0.5f + sideW * 0.5f), ARENA_HEIGHT * 0.5f, endZn }, sideW, ARENA_HEIGHT, WALL_THICK, wallCol);
    DrawCube({ 0, GOAL_HEIGHT + (ARENA_HEIGHT - GOAL_HEIGHT) * 0.5f, endZn }, GOAL_WIDTH, ARENA_HEIGHT - GOAL_HEIGHT, WALL_THICK, wallCol);

    // Goal markers (colored back walls a few units behind)
    float backOffset = 6.0f;
    DrawCube({ 0, GOAL_HEIGHT * 0.5f, endZp + backOffset }, GOAL_WIDTH, GOAL_HEIGHT, 0.5f, (Color){ 80, 160, 255, 200 });
    DrawCube({ 0, GOAL_HEIGHT * 0.5f, endZn - backOffset }, GOAL_WIDTH, GOAL_HEIGHT, 0.5f, (Color){ 255, 110, 90, 200 });

    // Goal frame (just colored bars at the opening for visibility)
    DrawCube({ -GOAL_WIDTH * 0.5f, GOAL_HEIGHT * 0.5f, endZp }, 0.3f, GOAL_HEIGHT, 0.3f, (Color){ 80, 160, 255, 255 });
    DrawCube({  GOAL_WIDTH * 0.5f, GOAL_HEIGHT * 0.5f, endZp }, 0.3f, GOAL_HEIGHT, 0.3f, (Color){ 80, 160, 255, 255 });
    DrawCube({  0,                  GOAL_HEIGHT,        endZp }, GOAL_WIDTH, 0.3f, 0.3f, (Color){ 80, 160, 255, 255 });

    DrawCube({ -GOAL_WIDTH * 0.5f, GOAL_HEIGHT * 0.5f, endZn }, 0.3f, GOAL_HEIGHT, 0.3f, (Color){ 255, 110, 90, 255 });
    DrawCube({  GOAL_WIDTH * 0.5f, GOAL_HEIGHT * 0.5f, endZn }, 0.3f, GOAL_HEIGHT, 0.3f, (Color){ 255, 110, 90, 255 });
    DrawCube({  0,                  GOAL_HEIGHT,        endZn }, GOAL_WIDTH, 0.3f, 0.3f, (Color){ 255, 110, 90, 255 });
}

static void DrawHUD(const Game& g, int screenW, int screenH) {
    // Score
    char buf[64];
    snprintf(buf, sizeof(buf), "BLUE  %d  -  %d  RED", g.player.score, g.ai.score);
    int fontSize = 36;
    int tw = MeasureText(buf, fontSize);
    DrawText(buf, screenW / 2 - tw / 2, 16, fontSize, RAYWHITE);

    // Boost bar
    int barW = 220, barH = 18;
    int bx = 24, by = screenH - 40;
    DrawRectangle(bx - 2, by - 2, barW + 4, barH + 4, (Color){ 0, 0, 0, 160 });
    DrawRectangle(bx, by, barW, barH, (Color){ 30, 30, 30, 200 });
    int fillW = (int)(barW * (g.player.boost / MAX_BOOST));
    Color bcol = (g.player.boost > 30.0f) ? (Color){ 255, 180, 60, 255 } : (Color){ 255, 90, 60, 255 };
    DrawRectangle(bx, by, fillW, barH, bcol);
    DrawText("BOOST", bx, by - 22, 18, RAYWHITE);

    // Speed (km/h-ish)
    float sp = sqrtf(g.player.vel.x * g.player.vel.x + g.player.vel.z * g.player.vel.z);
    snprintf(buf, sizeof(buf), "Speed: %.0f", sp);
    DrawText(buf, screenW - 160, screenH - 40, 20, RAYWHITE);

    // Goal banner
    if (g.justScored) {
        int bf = 60;
        int tw2 = MeasureText(g.scoreMsg.c_str(), bf);
        DrawText(g.scoreMsg.c_str(), screenW / 2 - tw2 / 2, screenH / 2 - bf / 2, bf, GOLD);
    }

    // Controls hint
    DrawText("WASD drive | SPACE jump | SHIFT boost | R reset | ESC quit",
             16, 16, 18, (Color){ 220, 220, 220, 200 });
}

// ---------- Main ----------
int main() {
    const int screenW = 1280;
    const int screenH = 720;

    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
    InitWindow(screenW, screenH, "Mini Rocket League (C++ / raylib)");
    SetTargetFPS(60);
    DisableCursor();

    Game g;
    InitGame(g);

    // Camera (chase cam behind player)
    Camera3D camera = { 0 };
    camera.position   = { 0.0f, 12.0f, -40.0f };
    camera.target     = { 0.0f, 2.0f, 0.0f };
    camera.up         = { 0.0f, 1.0f, 0.0f };
    camera.fovy       = 65.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 1.0f / 30.0f) dt = 1.0f / 30.0f; // clamp to keep physics stable

        // ---- Input ----
        float throttle = 0.0f;
        float steer    = 0.0f;
        if (IsKeyDown(KEY_W)) throttle += 1.0f;
        if (IsKeyDown(KEY_S)) throttle -= 1.0f;
        if (IsKeyDown(KEY_A)) steer    -= 1.0f;
        if (IsKeyDown(KEY_D)) steer    += 1.0f;
        bool jumpPressed = IsKeyPressed(KEY_SPACE);
        bool boostHeld   = IsKeyDown(KEY_LEFT_SHIFT);

        if (IsKeyPressed(KEY_R)) ResetPositions(g, false);

        // ---- Update ----
        if (g.resetTimer > 0.0f) {
            g.resetTimer -= dt;
            if (g.resetTimer <= 0.0f) ResetPositions(g, false);
        } else {
            UpdateCar(g.player, dt, throttle, steer, jumpPressed, boostHeld);
            UpdateAI(g, dt);
            UpdateBall(g.ball, dt);

            ResolveCarBallCollision(g.player, g.ball);
            ResolveCarBallCollision(g.ai, g.ball);

            // Goal detection: ball center past end wall through goal opening
            if (g.ball.pos.z > ARENA_LENGTH * 0.5f &&
                fabsf(g.ball.pos.x) < GOAL_WIDTH * 0.5f &&
                g.ball.pos.y < GOAL_HEIGHT) {
                g.player.score++;
                g.justScored = true;
                g.scoreMsg = "GOOOAL!  BLUE SCORES";
                g.resetTimer = 1.6f;
            } else if (g.ball.pos.z < -ARENA_LENGTH * 0.5f &&
                       fabsf(g.ball.pos.x) < GOAL_WIDTH * 0.5f &&
                       g.ball.pos.y < GOAL_HEIGHT) {
                g.ai.score++;
                g.justScored = true;
                g.scoreMsg = "GOOOAL!  RED SCORES";
                g.resetTimer = 1.6f;
            }
        }

        // ---- Camera ----
        // Chase cam: behind the player car along its negative-forward direction
        Vector3 fwd = g.player.forward();
        Vector3 desired = {
            g.player.pos.x - fwd.x * 11.0f,
            g.player.pos.y + 6.0f,
            g.player.pos.z - fwd.z * 11.0f
        };
        // Smoothly move
        float a = 1.0f - expf(-6.0f * dt);
        camera.position = Vector3Lerp(camera.position, desired, a);
        Vector3 lookAt = {
            g.player.pos.x + fwd.x * 6.0f,
            g.player.pos.y + 1.0f,
            g.player.pos.z + fwd.z * 6.0f
        };
        camera.target = Vector3Lerp(camera.target, lookAt, a);

        // ---- Draw ----
        BeginDrawing();
        ClearBackground((Color){ 18, 22, 30, 255 });

        BeginMode3D(camera);
            DrawArena();

            // Ball
            DrawSphere(g.ball.pos, BALL_RADIUS, (Color){ 240, 240, 240, 255 });
            DrawSphereWires(g.ball.pos, BALL_RADIUS + 0.01f, 12, 12, (Color){ 60, 60, 60, 255 });

            // Cars
            DrawCar(g.player);
            DrawCar(g.ai);

            // Boost trails (simple): draw a faint line behind the car if boosting
            if (IsKeyDown(KEY_LEFT_SHIFT) && g.player.boost > 0.0f) {
                Vector3 tail = {
                    g.player.pos.x - fwd.x * 2.0f,
                    g.player.pos.y - 0.2f,
                    g.player.pos.z - fwd.z * 2.0f
                };
                DrawSphere(tail, 0.5f, (Color){ 255, 160, 60, 200 });
                DrawSphere({ tail.x - fwd.x * 1.0f, tail.y, tail.z - fwd.z * 1.0f }, 0.35f, (Color){ 255, 90, 30, 180 });
            }

            // Grid for visual reference
            DrawGrid(40, 4.0f);
        EndMode3D();

        DrawHUD(g, screenW, screenH);
        DrawFPS(screenW - 90, 10);
        EndDrawing();
    }

    CloseWindow();
    return 0;
}

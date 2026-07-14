#include <G3D/Vector3.h>
#include <G3D/Matrix3.h>
#include <G3D/CoordinateFrame.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include <float.h>
#include <map>
#include <set>

// ============================================================================
// 1. CONSTANTS, ENUMS & CORE GEOMETRY CONFIGURATION
// ============================================================================

const float INSTABILITY_THRESHOLD = 0.005f;
const float SLEEP_LINEAR_THRESHOLD = 0.05f;
const float SLEEP_ANGULAR_THRESHOLD = 0.05f;
const float SLEEP_TIME_THRESHOLD = 2.0f;

enum ShapeType {
    SHAPE_SPHERE,
    SHAPE_BOX,
    SHAPE_CAPSULE
};

struct AABB {
    G3D::Vector3 min;
    G3D::Vector3 max;

    AABB() : min(G3D::Vector3::zero()), max(G3D::Vector3::zero()) {}
    AABB(const G3D::Vector3& _min, const G3D::Vector3& _max) : min(_min), max(_max) {}

    bool intersects(const AABB& other) const {
        return (min.x <= other.max.x && max.x >= other.min.x) &&
               (min.y <= other.max.y && max.y >= other.min.y) &&
               (min.z <= other.max.z && max.z >= other.min.z);
    }

    void expand(float amount) {
        min -= G3D::Vector3(amount, amount, amount);
        max += G3D::Vector3(amount, amount, amount);
    }
};

// ============================================================================
// 2. RIGID BODY DEFINITION WITH STATE MANAGEMENT (SLEEPING & ISLANDS)
// ============================================================================

struct RigidBody {
    int id;
    bool isStatic;
    bool isSleeping;
    float sleepTimer;

    // Linear State Space
    G3D::Vector3 position;
    G3D::Vector3 velocity;
    G3D::Vector3 force;
    float mass;
    float invMass;

    // Angular State Space
    G3D::Matrix3 orientation;
    G3D::Vector3 angularVelocity;
    G3D::Vector3 torque;
    G3D::Vector3 localInertia; 
    G3D::Matrix3 invInertiaWorld;

    // Shape Geometry Data
    ShapeType shapeType;
    G3D::Vector3 boxHalfExtents; 
    float radius;                
    float height; // Used if SHAPE_CAPSULE

    // Physical Material Settings
    float restitution;
    float friction;

    // Solver Island Bookkeeping
    int islandID;

    RigidBody() : 
        id(-1), isStatic(false), isSleeping(false), sleepTimer(0.0f),
        position(G3D::Vector3::zero()), velocity(G3D::Vector3::zero()), force(G3D::Vector3::zero()),
        mass(1.0f), invMass(1.0f), orientation(G3D::Matrix3::identity()), 
        angularVelocity(G3D::Vector3::zero()), torque(G3D::Vector3::zero()),
        localInertia(G3D::Vector3(1, 1, 1)), invInertiaWorld(G3D::Matrix3::zero()),
        shapeType(SHAPE_BOX), boxHalfExtents(G3D::Vector3(0.5f, 0.5f, 0.5f)), radius(0.5f), height(1.0f),
        restitution(0.2f), friction(0.4f), islandID(-1) {}

    void computeInertia() {
        if (isStatic) {
            invMass = 0.0f;
            invInertiaWorld = G3D::Matrix3::zero();
            return;
        }
        invMass = 1.0f / mass;

        if (shapeType == SHAPE_SPHERE) {
            float i = 0.4f * mass * radius * radius;
            localInertia = G3D::Vector3(i, i, i);
        } else if (shapeType == SHAPE_BOX) {
            float x2 = (boxHalfExtents.x * 2.0f) * (boxHalfExtents.x * 2.0f);
            float y2 = (boxHalfExtents.y * 2.0f) * (boxHalfExtents.y * 2.0f);
            float z2 = (boxHalfExtents.z * 2.0f) * (boxHalfExtents.z * 2.0f);
            localInertia.x = (1.0f / 12.0f) * mass * (y2 + z2);
            localInertia.y = (1.0f / 12.0f) * mass * (x2 + z2);
            localInertia.z = (1.0f / 12.0f) * mass * (x2 + y2);
        } else if (shapeType == SHAPE_CAPSULE) {
            // Approximated cylinder cylinder inertia
            float r2 = radius * radius;
            float h2 = height * height;
            float massCylinder = mass * 0.8f;
            localInertia.y = 0.5f * massCylinder * r2;
            float axial = (1.0f / 12.0f) * massCylinder * h2 + 0.25f * massCylinder * r2;
            localInertia.x = axial;
            localInertia.z = axial;
        }

        G3D::Matrix3 invLocal = G3D::Matrix3::zero();
        invLocal[0][0] = 1.0f / localInertia.x;
        invLocal[1][1] = 1.0f / localInertia.y;
        invLocal[2][2] = 1.0f / localInertia.z;

        invInertiaWorld = orientation * invLocal * orientation.transpose();
    }

    G3D::CoordinateFrame getTransform() const {
        return G3D::CoordinateFrame(orientation, position);
    }

    void applyForce(const G3D::Vector3& f, const G3D::Vector3& point) {
        if (isStatic) return;
        wakeUp();
        force += f;
        torque += (point - position).cross(f);
    }

    void wakeUp() {
        if (isSleeping) {
            isSleeping = false;
            sleepTimer = 0.0f;
            velocity = G3D::Vector3::zero();
            angularVelocity = G3D::Vector3::zero();
        }
    }

    void updateSleepingState(float dt) {
        if (isStatic) return;

        float speedSq = velocity.squaredLength();
        float rotSpeedSq = angularVelocity.squaredLength();

        if (speedSq < SLEEP_LINEAR_THRESHOLD * SLEEP_LINEAR_THRESHOLD &&
            rotSpeedSq < SLEEP_ANGULAR_THRESHOLD * SLEEP_ANGULAR_THRESHOLD) {
            sleepTimer += dt;
            if (sleepTimer >= SLEEP_TIME_THRESHOLD) {
                isSleeping = true;
                velocity = G3D::Vector3::zero();
                angularVelocity = G3D::Vector3::zero();
            }
        } else {
            sleepTimer = 0.0f;
            isSleeping = false;
        }
    }

    AABB getAABB() const {
        AABB box;
        if (shapeType == SHAPE_SPHERE) {
            G3D::Vector3 r(radius, radius, radius);
            box.min = position - r;
            box.max = position + r;
        } else if (shapeType == SHAPE_BOX) {
            G3D::Vector3 rX = orientation.column(0) * boxHalfExtents.x;
            G3D::Vector3 rY = orientation.column(1) * boxHalfExtents.y;
            G3D::Vector3 rZ = orientation.column(2) * boxHalfExtents.z;

            G3D::Vector3 extents(
                std::abs(rX.x) + std::abs(rY.x) + std::abs(rZ.x),
                std::abs(rX.y) + std::abs(rY.y) + std::abs(rZ.y),
                std::abs(rX.z) + std::abs(rY.z) + std::abs(rZ.z)
            );
            box.min = position - extents;
            box.max = position + extents;
        } else if (shapeType == SHAPE_CAPSULE) {
            G3D::Vector3 axis = orientation.column(1) * (height * 0.5f);
            G3D::Vector3 p1 = position + axis;
            G3D::Vector3 p2 = position - axis;
            box.min = G3D::Vector3::min(p1, p2) - G3D::Vector3(radius, radius, radius);
            box.max = G3D::Vector3::max(p1, p2) + G3D::Vector3(radius, radius, radius);
        }
        return box;
    }
};

// ============================================================================
// 3. BROADPHASE SYSTEM (BVH TREE SIMULATOR)
// ============================================================================

struct BVHNode {
    AABB box;
    BVHNode* left;
    BVHNode* right;
    RigidBody* body;

    BVHNode() : left(nullptr), right(nullptr), body(nullptr) {}
    ~BVHNode() {
        delete left;
        delete right;
    }
    bool isLeaf() const { return body != nullptr; }
};

class BVHTree {
private:
    BVHNode* root;

    BVHNode* buildRecursive(std::vector<RigidBody*>& bodies, int start, int end, int axis) {
        if (start >= end) return nullptr;
        
        BVHNode* node = new BVHNode();
        if (end - start == 1) {
            node->body = bodies[start];
            node->box = bodies[start]->getAABB();
            return node;
        }

        // Sort elements along primary cutting axis coordinate
        std::sort(bodies.begin() + start, bodies.begin() + end, [axis](RigidBody* a, RigidBody* b) {
            return a->position[axis] < b->position[axis];
        });

        int mid = start + (end - start) / 2;
        node->left = buildRecursive(bodies, start, mid, (axis + 1) % 3);
        node->right = buildRecursive(bodies, mid, end, (axis + 1) % 3);

        // Merge bounding spaces
        if (node->left && node->right) {
            node->box.min = G3D::Vector3::min(node->left->box.min, node->right->box.min);
            node->box.max = G3D::Vector3::max(node->left->box.max, node->right->box.max);
        }
        return node;
    }

    void queryOverlapsRecursive(BVHNode* n, RigidBody* body, const AABB& box, std::vector<RigidBody*>& results) {
        if (!n || !n->box.intersects(box)) return;
        
        if (n->isLeaf()) {
            if (n->body != body) {
                results.push_back(n->body);
            }
            return;
        }
        queryOverlapsRecursive(n->left, body, box, results);
        queryOverlapsRecursive(n->right, body, box, results);
    }

public:
    BVHTree() : root(nullptr) {}
    ~BVHTree() { clear(); }

    void clear() {
        delete root;
        root = nullptr;
    }

    void rebuild(std::vector<RigidBody*>& bodies) {
        clear();
        if (bodies.empty()) return;
        root = buildRecursive(bodies, 0, static_cast<int>(bodies.size()), 0);
    }

    void queryOverlaps(RigidBody* body, const AABB& box, std::vector<RigidBody*>& results) {
        queryOverlapsRecursive(root, body, box, results);
    }
};

// ============================================================================
// 4. SAT COLLISION SYSTEMS & GEOMETRIC CONTACT CLIPPERS
// ============================================================================

struct OBB {
    G3D::Vector3 center;
    G3D::Vector3 extents;
    G3D::Vector3 axes[3];
};

OBB GetOBB(const RigidBody* b) {
    OBB obb;
    obb.center = b->position;
    obb.extents = b->boxHalfExtents;
    obb.axes[0] = b->orientation.column(0);
    obb.axes[1] = b->orientation.column(1);
    obb.axes[2] = b->orientation.column(2);
    return obb;
}

struct ClipVertex {
    G3D::Vector3 v;
};

typedef std::vector<ClipVertex> PolygonFace;

void ClipPolygon(const PolygonFace& input, const G3D::Vector3& clipNormal, float clipDistance, PolygonFace& output) {
    if (input.empty()) return;

    ClipVertex prev = input.back();
    float prevDistance = prev.v.dot(clipNormal) - clipDistance;

    for (size_t i = 0; i < input.size(); ++i) {
        ClipVertex curr = input[i];
        float currDistance = curr.v.dot(clipNormal) - clipDistance;

        if (prevDistance <= 0.0f && currDistance <= 0.0f) {
            output.push_back(curr);
        } else if (prevDistance <= 0.0f && currDistance > 0.0f) {
            float t = prevDistance / (prevDistance - currDistance);
            ClipVertex intersection;
            intersection.v = prev.v + (curr.v - prev.v) * t;
            output.push_back(intersection);
        } else if (prevDistance > 0.0f && currDistance <= 0.0f) {
            float t = prevDistance / (prevDistance - currDistance);
            ClipVertex intersection;
            intersection.v = prev.v + (curr.v - prev.v) * t;
            output.push_back(intersection);
            output.push_back(curr);
        }
        prev = curr;
        prevDistance = currDistance;
    }
}

std::vector<G3D::Vector3> GetOBBVertices(const OBB& obb) {
    std::vector<G3D::Vector3> vertices(8);
    G3D::Vector3 dx = obb.axes[0] * obb.extents.x;
    G3D::Vector3 dy = obb.axes[1] * obb.extents.y;
    G3D::Vector3 dz = obb.axes[2] * obb.extents.z;

    vertices[0] = obb.center - dx - dy - dz;
    vertices[1] = obb.center + dx - dy - dz;
    vertices[2] = obb.center + dx + dy - dz;
    vertices[3] = obb.center - dx + dy - dz;
    vertices[4] = obb.center - dx - dy + dz;
    vertices[5] = obb.center + dx - dy + dz;
    vertices[6] = obb.center + dx + dy + dz;
    vertices[7] = obb.center - dx + dy + dz;
    return vertices;
}

int GetIncidentFace(const OBB& obb, const G3D::Vector3& normal) {
    float maxDot = -FLT_MAX;
    int bestFace = 0;
    for (int i = 0; i < 6; ++i) {
        G3D::Vector3 faceNormal = obb.axes[i % 3] * ((i < 3) ? 1.0f : -1.0f);
        float d = faceNormal.dot(normal);
        if (d > maxDot) {
            maxDot = d;
            bestFace = i;
        }
    }
    return bestFace;
}

PolygonFace GetOBBFace(const OBB& obb, int faceIndex) {
    PolygonFace face;
    std::vector<G3D::Vector3> verts = GetOBBVertices(obb);
    int faceTable[6][4] = {
        {1, 2, 6, 5}, // +X
        {3, 2, 6, 7}, // +Y
        {4, 5, 6, 7}, // +Z
        {0, 3, 7, 4}, // -X
        {0, 1, 5, 4}, // -Y
        {0, 1, 2, 3}  // -Z
    };
    for (int i = 0; i < 4; ++i) {
        ClipVertex cv;
        cv.v = verts[faceTable[faceIndex][i]];
        face.push_back(cv);
    }
    return face;
}

void GetInterval(const OBB& obb, const G3D::Vector3& axis, float& minProj, float& maxProj) {
    float r = obb.extents.x * std::abs(axis.dot(obb.axes[0])) +
              obb.extents.y * std::abs(axis.dot(obb.axes[1])) +
              obb.extents.z * std::abs(axis.dot(obb.axes[2]));
    float c = obb.center.dot(axis);
    minProj = c - r;
    maxProj = c + r;
}

float TestAxis(const OBB& obbA, const OBB& obbB, const G3D::Vector3& axis, int& axisCode, int currentCode) {
    if (axis.squaredLength() < 0.0001f) return FLT_MAX;
    
    G3D::Vector3 normalizedAxis = axis.direction();
    float minA, maxA, minB, maxB;
    GetInterval(obbA, normalizedAxis, minA, maxA);
    GetInterval(obbB, normalizedAxis, minB, maxB);

    if (minA >= maxB || minB >= maxA) return -1.0f; // Separation

    float overlap1 = maxA - minB;
    float overlap2 = maxB - minA;
    float overlap = std::min(overlap1, overlap2);

    axisCode = currentCode;
    return overlap;
}

struct Contact {
    G3D::Vector3 position;
    G3D::Vector3 normal;
    float penetration;
    
    float lambdaNormal;
    float lambdaTangent1;
    float lambdaTangent2;

    Contact() : position(G3D::Vector3::zero()), normal(G3D::Vector3::zero()), penetration(0.0f),
                lambdaNormal(0.0f), lambdaTangent1(0.0f), lambdaTangent2(0.0f) {}
};

struct Manifold {
    RigidBody* bodyA;
    RigidBody* bodyB;
    std::vector<Contact> contacts;
};

// Collision detection routines
bool SphereVsSphere(RigidBody* a, RigidBody* b, Manifold& m) {
    G3D::Vector3 delta = b->position - a->position;
    float distSq = delta.squaredLength();
    float radiusSum = a->radius + b->radius;

    if (distSq >= radiusSum * radiusSum) return false;

    float dist = std::sqrt(distSq);
    m.bodyA = a;
    m.bodyB = b;
    
    Contact c;
    c.normal = (dist > 0.0f) ? (delta / dist) : G3D::Vector3::unitY();
    c.penetration = radiusSum - dist;
    c.position = a->position + c.normal * a->radius;
    m.contacts.push_back(c);
    return true;
}

bool SphereVsBox(RigidBody* sphere, RigidBody* box, Manifold& m) {
    OBB obb = GetOBB(box);
    G3D::Vector3 localSpherePos = box->getTransform().toObjectSpace(sphere->position);

    G3D::Vector3 localClosest;
    localClosest.x = std::max(-obb.extents.x, std::min(localSpherePos.x, obb.extents.x));
    localClosest.y = std::max(-obb.extents.y, std::min(localSpherePos.y, obb.extents.y));
    localClosest.z = std::max(-obb.extents.z, std::min(localSpherePos.z, obb.extents.z));

    G3D::Vector3 worldClosest = box->getTransform().toWorldSpace(localClosest);
    G3D::Vector3 delta = sphere->position - worldClosest;
    float distSq = delta.squaredLength();

    if (distSq >= sphere->radius * sphere->radius) return false;

    float dist = std::sqrt(distSq);
    m.bodyA = sphere;
    m.bodyB = box;

    Contact c;
    c.normal = (dist > 0.0f) ? (delta / dist) : (sphere->position - box->position).direction();
    c.penetration = sphere->radius - dist;
    c.position = worldClosest;
    m.contacts.push_back(c);
    return true;
}

bool BoxVsBox(RigidBody* a, RigidBody* b, Manifold& m) {
    OBB obbA = GetOBB(a);
    OBB obbB = GetOBB(b);

    float minPenetration = FLT_MAX;
    int bestAxisCode = -1;

    for (int i = 0; i < 3; ++i) {
        float pen = TestAxis(obbA, obbB, obbA.axes[i], bestAxisCode, i);
        if (pen < 0.0f) return false;
        if (pen < minPenetration) { minPenetration = pen; bestAxisCode = i; }
    }
    for (int i = 0; i < 3; ++i) {
        float pen = TestAxis(obbA, obbB, obbB.axes[i], bestAxisCode, i + 3);
        if (pen < 0.0f) return false;
        if (pen < minPenetration) { minPenetration = pen; bestAxisCode = i + 3; }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            G3D::Vector3 crossAxis = obbA.axes[i].cross(obbB.axes[j]);
            float pen = TestAxis(obbA, obbB, crossAxis, bestAxisCode, 6 + (i * 3) + j);
            if (pen < 0.0f) return false;
            if (pen < minPenetration) { minPenetration = pen; bestAxisCode = 6 + (i * 3) + j; }
        }
    }

    if (bestAxisCode == -1) return false;

    G3D::Vector3 normal;
    if (bestAxisCode < 3) {
        normal = obbA.axes[bestAxisCode];
    } else if (bestAxisCode < 6) {
        normal = obbB.axes[bestAxisCode - 3];
    } else {
        int i = (bestAxisCode - 6) / 3;
        int j = (bestAxisCode - 6) % 3;
        normal = obbA.axes[i].cross(obbB.axes[j]);
    }

    if (normal.dot(obbB.center - obbA.center) < 0.0f) {
        normal = -normal;
    }

    m.bodyA = a;
    m.bodyB = b;

    OBB refOBB = (bestAxisCode < 3) ? obbA : obbB;
    OBB incOBB = (bestAxisCode < 3) ? obbB : obbA;
    bool isAReference = (bestAxisCode < 3);

    int incidentFaceIndex = GetIncidentFace(incOBB, -normal);
    PolygonFace incidentFace = GetOBBFace(incOBB, incidentFaceIndex);

    int refFaceIndex = GetIncidentFace(refOBB, normal);
    G3D::Vector3 refNorm = refOBB.axes[refFaceIndex % 3] * ((refFaceIndex < 3) ? 1.0f : -1.0f);

    int sideAxis1 = (refFaceIndex % 3 + 1) % 3;
    int sideAxis2 = (refFaceIndex % 3 + 2) % 3;

    G3D::Vector3 s1 = refOBB.axes[sideAxis1];
    G3D::Vector3 s2 = refOBB.axes[sideAxis2];

    PolygonFace clipped1, clipped2, finalClipped;
    ClipPolygon(incidentFace, s1, refOBB.center.dot(s1) - refOBB.extents[sideAxis1], clipped1);
    ClipPolygon(clipped1, -s1, -refOBB.center.dot(s1) - refOBB.extents[sideAxis1], clipped2);
    ClipPolygon(clipped2, s2, refOBB.center.dot(s2) - refOBB.extents[sideAxis2], clipped1);
    ClipPolygon(clipped1, -s2, -refOBB.center.dot(s2) - refOBB.extents[sideAxis2], finalClipped);

    float refFaceOffset = refOBB.center.dot(refNorm) + refOBB.extents[refFaceIndex % 3];
    for (auto& vertex : finalClipped) {
        float pen = refFaceOffset - vertex.v.dot(refNorm);
        if (pen >= 0.0f) {
            Contact contact;
            contact.penetration = pen;
            contact.normal = normal;
            contact.position = vertex.v + normal * (isAReference ? 0.0f : pen);
            m.contacts.push_back(contact);
        }
    }

    return !m.contacts.empty();
}

bool CapsuleVsCapsule(RigidBody* a, RigidBody* b, Manifold& m) {
    G3D::Vector3 a_axis = a->orientation.column(1) * (a->height * 0.5f);
    G3D::Vector3 b_axis = b->orientation.column(1) * (b->height * 0.5f);

    G3D::Vector3 a_p1 = a->position + a_axis;
    G3D::Vector3 a_p2 = a->position - a_axis;
    G3D::Vector3 b_p1 = b->position + b_axis;
    G3D::Vector3 b_p2 = b->position - b_axis;

    // Segment-to-segment closest point algorithm
    G3D::Vector3 u = a_p2 - a_p1;
    G3D::Vector3 v = b_p2 - b_p1;
    G3D::Vector3 w = a_p1 - b_p1;
    float sc, tc;

    float d1 = u.dot(u);
    float d2 = v.dot(v);
    float d3 = v.dot(w);
    float d4 = u.dot(v);
    float d5 = u.dot(w);

    float denom = d1 * d2 - d4 * d4;

    if (denom < 0.0001f) {
        sc = 0.0f;
        tc = (d4 > d2 ? d5 / d4 : d3 / d2);
    } else {
        sc = (d4 * d3 - d2 * d5) / denom;
        tc = (d1 * d3 - d4 * d5) / denom;
    }

    sc = std::max(0.0f, std::min(sc, 1.0f));
    tc = std::max(0.0f, std::min(tc, 1.0f));

    G3D::Vector3 closestA = a_p1 + u * sc;
    G3D::Vector3 closestB = b_p1 + v * tc;

    G3D::Vector3 delta = closestB - closestA;
    float distSq = delta.squaredLength();
    float rSum = a->radius + b->radius;

    if (distSq >= rSum * rSum) return false;

    float dist = std::sqrt(distSq);
    m.bodyA = a;
    m.bodyB = b;

    Contact c;
    c.normal = (dist > 0.0f) ? (delta / dist) : G3D::Vector3::unitY();
    c.penetration = rSum - dist;
    c.position = closestA + c.normal * a->radius;
    m.contacts.push_back(c);
    return true;
}

bool GenerateManifold(RigidBody* a, RigidBody* b, Manifold& m) {
    if (a->shapeType == SHAPE_SPHERE && b->shapeType == SHAPE_SPHERE) {
        return SphereVsSphere(a, b, m);
    } else if (a->shapeType == SHAPE_SPHERE && b->shapeType == SHAPE_BOX) {
        return SphereVsBox(a, b, m);
    } else if (a->shapeType == SHAPE_BOX && b->shapeType == SHAPE_SPHERE) {
        bool collide = SphereVsBox(b, a, m);
        if (collide) for (auto& c : m.contacts) c.normal = -c.normal;
        return collide;
    } else if (a->shapeType == SHAPE_BOX && b->shapeType == SHAPE_BOX) {
        return BoxVsBox(a, b, m);
    } else if (a->shapeType == SHAPE_CAPSULE && b->shapeType == SHAPE_CAPSULE) {
        return CapsuleVsCapsule(a, b, m);
    }
    return false;
}

// ============================================================================
// 5. MODULAR STRUCTURAL JOINT CLASS SYSTEM (WELDS, HINGES, AND SLIDERS)
// ============================================================================

enum JointType {
    JOINT_WELD,
    JOINT_HINGE,
    JOINT_PRISMATIC
};

struct JointConstraint {
    JointType type;
    RigidBody* bodyA;
    RigidBody* bodyB;

    // Anchor configuration offsets local to respective frames
    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;
    
    // Limits
    G3D::Vector3 localHingeAxis; // Axis rotation limit vector (Hinges)
    float minLimit;
    float maxLimit;

    // Solver working variables
    G3D::Vector3 rA;
    G3D::Vector3 rB;
    float jDiagonal[3];
    float bias[3];
    G3D::Vector3 axis[3];
    float impulseAccumulator[3];

    JointConstraint() : 
        type(JOINT_WELD), bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        localHingeAxis(G3D::Vector3::unitY()), minLimit(-FLT_MAX), maxLimit(FLT_MAX) {
        for (int i = 0; i < 3; ++i) {
            jDiagonal[i] = 0.0f;
            bias[i] = 0.0f;
            axis[i] = G3D::Vector3::zero();
            impulseAccumulator[i] = 0.0f;
        }
    }
};

// ============================================================================
// 6. IMPLICIT RESOLUTION PIPELINE (PROJECTED GAUSS-SEIDEL RESOLVER)
// ============================================================================

struct SolverJoint {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 rA;
    G3D::Vector3 rB;
    G3D::Vector3 normal;

    float jDiagonal;
    float bias;
    float limitLower;
    float limitUpper;

    float appliedImpulse;
};

class ImPlicitNgineWorld {
private:
    std::vector<RigidBody*> bodies;
    std::vector<Manifold> manifolds;
    std::vector<JointConstraint> joints;
    std::vector<SolverJoint> solverJoints;
    BVHTree broadphase;
    G3D::Vector3 gravity;

    // Islands bookkeepers
    std::vector<std::vector<RigidBody*>> islands;

public:
    ImPlicitNgineWorld() : gravity(G3D::Vector3(0.0f, -9.81f, 0.0f)) {}

    ~ImPlicitNgineWorld() {
        for (auto b : bodies) delete b;
    }

    void addBody(RigidBody* b) {
        b->id = static_cast<int>(bodies.size());
        b->computeInertia();
        bodies.push_back(b);
    }

    void addWeldJoint(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor) {
        JointConstraint j;
        j.type = JOINT_WELD;
        j.bodyA = a;
        j.bodyB = b;
        j.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        j.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        joints.push_back(j);
    }

    void addHingeJoint(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor, const G3D::Vector3& localHingeAxis) {
        JointConstraint j;
        j.type = JOINT_HINGE;
        j.bodyA = a;
        j.bodyB = b;
        j.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        j.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        j.localHingeAxis = localHingeAxis;
        joints.push_back(j);
    }

    // Graph tracking dynamic constraints to build structural solver groupings
    void buildIslands() {
        for (auto b : bodies) {
            b->islandID = -1;
        }

        islands.clear();
        std::vector<RigidBody*> queue;

        for (auto seed : bodies) {
            if (seed->isStatic || seed->islandID != -1 || seed->isSleeping) continue;

            std::vector<RigidBody*> island;
            queue.push_back(seed);
            seed->islandID = static_cast<int>(islands.size());

            size_t head = 0;
            while (head < queue.size()) {
                RigidBody* curr = queue[head++];
                island.push_back(curr);

                // Crawl contacts to find connected bodies
                for (auto& m : manifolds) {
                    RigidBody* other = nullptr;
                    if (m.bodyA == curr) other = m.bodyB;
                    else if (m.bodyB == curr) other = m.bodyA;

                    if (other && !other->isStatic && other->islandID == -1) {
                        other->islandID = seed->islandID;
                        other->wakeUp();
                        queue.push_back(other);
                    }
                }

                // Crawl explicit structural joints
                for (auto& j : joints) {
                    RigidBody* other = nullptr;
                    if (j.bodyA == curr) other = j.bodyB;
                    else if (j.bodyB == curr) other = j.bodyA;

                    if (other && !other->isStatic && other->islandID == -1) {
                        other->islandID = seed->islandID;
                        other->wakeUp();
                        queue.push_back(other);
                    }
                }
            }
            islands.push_back(island);
            queue.clear();
        }
    }

    void buildJointMatrices(float dt) {
        for (auto& j : joints) {
            j.rA = j.bodyA->getTransform().toWorldSpace(j.localAnchorA) - j.bodyA->position;
            j.rB = j.bodyB->getTransform().toWorldSpace(j.localAnchorB) - j.bodyB->position;

            G3D::Vector3 currentAnchorA = j.bodyA->position + j.rA;
            G3D::Vector3 currentAnchorB = j.bodyB->position + j.rB;
            G3D::Vector3 distanceError = currentAnchorB - currentAnchorA;

            if (j.type == JOINT_WELD) {
                // Setup 3 Linear Constraints to preserve the static weld anchor point
                for (int i = 0; i < 3; ++i) {
                    j.axis[i] = (i == 0) ? G3D::Vector3::unitX() : ((i == 1) ? G3D::Vector3::unitY() : G3D::Vector3::unitZ());
                    
                    G3D::Vector3 rA_cross_axis = j.rA.cross(j.axis[i]);
                    G3D::Vector3 rB_cross_axis = j.rB.cross(j.axis[i]);

                    float invMassSum = j.bodyA->invMass + j.bodyB->invMass;
                    float rotInertiaSum = rA_cross_axis.dot(j.bodyA->invInertiaWorld * rA_cross_axis) +
                                          rB_cross_axis.dot(j.bodyB->invInertiaWorld * rB_cross_axis);

                    j.jDiagonal[i] = 1.0f / (invMassSum + rotInertiaSum);
                    j.bias[i] = -(0.25f / dt) * distanceError.dot(j.axis[i]);
                }
            } else if (j.type == JOINT_HINGE) {
                // Lock 2 linear directions, but allow free angular velocity along localHingeAxis
                G3D::Vector3 worldHingeAxis = j.bodyA->orientation * j.localHingeAxis;
                G3D::Vector3 t1, t2;
                worldHingeAxis.getCoordinateSystem(t1, t2);

                j.axis[0] = t1;
                j.axis[1] = t2;

                for (int i = 0; i < 2; ++i) {
                    G3D::Vector3 rA_cross_axis = j.rA.cross(j.axis[i]);
                    G3D::Vector3 rB_cross_axis = j.rB.cross(j.axis[i]);

                    float invMassSum = j.bodyA->invMass + j.bodyB->invMass;
                    float rotInertiaSum = rA_cross_axis.dot(j.bodyA->invInertiaWorld * rA_cross_axis) +
                                          rB_cross_axis.dot(j.bodyB->invInertiaWorld * rB_cross_axis);

                    j.jDiagonal[i] = 1.0f / (invMassSum + rotInertiaSum);
                    j.bias[i] = -(0.25f / dt) * distanceError.dot(j.axis[i]);
                }
            }
        }
    }

    void buildContactConstraints(float dt) {
        solverJoints.clear();

        // 1. Convert joints constraints into linear row constraints
        for (auto& j : joints) {
            int rows = (j.type == JOINT_WELD) ? 3 : 2;
            for (int r = 0; r < rows; ++r) {
                SolverJoint sJoint;
                sJoint.bodyA = j.bodyA;
                sJoint.bodyB = j.bodyB;
                sJoint.rA = j.rA;
                sJoint.rB = j.rB;
                sJoint.normal = j.axis[r];
                sJoint.jDiagonal = j.jDiagonal[r];
                sJoint.bias = j.bias[r];
                sJoint.limitLower = -FLT_MAX;
                sJoint.limitUpper = FLT_MAX;
                sJoint.appliedImpulse = j.impulseAccumulator[r];
                solverJoints.push_back(sJoint);
            }
        }

        // 2. Convert contact manifolds into linear row constraints
        for (auto& m : manifolds) {
            RigidBody* A = m.bodyA;
            RigidBody* B = m.bodyB;

            for (auto& contact : m.contacts) {
                SolverJoint cNormal;
                cNormal.bodyA = A;
                cNormal.bodyB = B;
                cNormal.normal = contact.normal;
                cNormal.rA = contact.position - A->position;
                cNormal.rB = contact.position - B->position;

                float invMassSum = A->invMass + B->invMass;
                G3D::Vector3 rnA = cNormal.rA.cross(contact.normal);
                G3D::Vector3 rnB = cNormal.rB.cross(contact.normal);
                float rotInertiaSum = rnA.dot(A->invInertiaWorld * rnA) + rnB.dot(B->invInertiaWorld * rnB);

                cNormal.jDiagonal = 1.0f / (invMassSum + rotInertiaSum);
                cNormal.limitLower = 0.0f;
                cNormal.limitUpper = FLT_MAX;
                cNormal.appliedImpulse = contact.lambdaNormal;

                G3D::Vector3 relativeVel = (B->velocity + B->angularVelocity.cross(cNormal.rB)) -
                                           (A->velocity + A->angularVelocity.cross(cNormal.rA));
                float relNormalVel = relativeVel.dot(contact.normal);

                float e = std::min(A->restitution, B->restitution);
                float restitutionTerm = -e * relNormalVel;

                float beta = 0.2f; 
                float slop = 0.01f;
                float penetrationTerm = -(beta / dt) * std::max(0.0f, contact.penetration - slop);

                cNormal.bias = penetrationTerm + restitutionTerm;
                solverJoints.push_back(cNormal);

                // Tangential Friction Rows Setup
                G3D::Vector3 tangent1, tangent2;
                contact.normal.getCoordinateSystem(tangent1, tangent2);

                for (int t = 0; t < 2; ++t) {
                    SolverJoint cFriction;
                    cFriction.bodyA = A;
                    cFriction.bodyB = B;
                    cFriction.normal = (t == 0) ? tangent1 : tangent2;
                    cFriction.rA = cNormal.rA;
                    cFriction.rB = cNormal.rB;

                    G3D::Vector3 rtA = cFriction.rA.cross(cFriction.normal);
                    G3D::Vector3 rtB = cFriction.rB.cross(cFriction.normal);
                    float rotFrictionSum = rtA.dot(A->invInertiaWorld * rtA) + rtB.dot(B->invInertiaWorld * rtB);

                    cFriction.jDiagonal = 1.0f / (invMassSum + rotFrictionSum);
                    cFriction.bias = 0.0f;
                    
                    // Dynamic Coulomb limits scaling
                    cFriction.limitLower = -A->friction * contact.lambdaNormal;
                    cFriction.limitUpper = A->friction * contact.lambdaNormal;
                    cFriction.appliedImpulse = (t == 0) ? contact.lambdaTangent1 : contact.lambdaTangent2;

                    solverJoints.push_back(cFriction);
                }
            }
        }
    }

    void solveLCP(int iterations) {
        for (int iter = 0; iter < iterations; ++iter) {
            for (auto& s : solverJoints) {
                RigidBody* A = s.bodyA;
                RigidBody* B = s.bodyB;

                G3D::Vector3 vA = A->velocity + A->angularVelocity.cross(s.rA);
                G3D::Vector3 vB = B->velocity + B->angularVelocity.cross(s.rB);
                G3D::Vector3 relativeVelocity = vB - vA;

                float jv = relativeVelocity.dot(s.normal);
                float lambdaDelta = s.jDiagonal * (s.bias - jv);

                float oldImpulse = s.appliedImpulse;
                s.appliedImpulse = std::max(s.limitLower, std::min(oldImpulse + lambdaDelta, s.limitUpper));
                lambdaDelta = s.appliedImpulse - oldImpulse;

                G3D::Vector3 impulseVec = s.normal * lambdaDelta;

                A->velocity -= impulseVec * A->invMass;
                A->angularVelocity -= A->invInertiaWorld * s.rA.cross(impulseVec);

                B->velocity += impulseVec * B->invMass;
                B->angularVelocity += B->invInertiaWorld * s.rB.cross(impulseVec);
            }
        }
    }

    void step(float dt) {
        // 1. Integrate Forces (Explicit state update phase)
        for (auto b : bodies) {
            if (b->isStatic || b->isSleeping) continue;
            b->velocity += (gravity + (b->force * b->invMass)) * dt;
            b->angularVelocity += (b->invInertiaWorld * b->torque) * dt;
        }

        // 2. Broadphase Optimization (BVH Tree sweep)
        broadphase.rebuild(bodies);
        manifolds.clear();

        for (auto bA : bodies) {
            if (bA->isStatic && bA->isSleeping) continue;

            AABB searchBox = bA->getAABB();
            searchBox.expand(0.1f); // Safe expansion boundary slop

            std::vector<RigidBody*> potentialColliders;
            broadphase.queryOverlaps(bA, searchBox, potentialColliders);

            for (auto bB : potentialColliders) {
                if (bA->id < bB->id) { // Prevent duplicate checks
                    Manifold m;
                    if (GenerateManifold(bA, bB, m)) {
                        manifolds.push_back(m);
                    }
                }
            }
        }

        // 3. Build Islands & Put unneeded parts to sleep
        buildIslands();

        // 4. Build constraint equations
        buildJointMatrices(dt);
        buildContactConstraints(dt);

        // 5. Solve equations iteratively (Implicit convergence)
        solveLCP(15);

        // 6. Cache impulses back to persistent vectors for stability (Warm Starting support)
        size_t contactIndex = 0;
        size_t jointCount = joints.size();
        size_t jointRowsOffset = 0;

        for (auto& j : joints) {
            int rows = (j.type == JOINT_WELD) ? 3 : 2;
            for (int r = 0; r < rows; ++r) {
                j.impulseAccumulator[r] = solverJoints[jointRowsOffset++].appliedImpulse;
            }
        }

        for (auto& m : manifolds) {
            for (auto& contact : m.contacts) {
                size_t offset = jointRowsOffset + contactIndex * 3;
                if (offset < solverJoints.size()) {
                    contact.lambdaNormal = solverJoints[offset].appliedImpulse;
                    contact.lambdaTangent1 = solverJoints[offset + 1].appliedImpulse;
                    contact.lambdaTangent2 = solverJoints[offset + 2].appliedImpulse;
                }
                contactIndex++;
            }
        }

        // 7. Dynamic Kinematic Integration Step
        for (auto b : bodies) {
            if (b->isStatic || b->isSleeping) continue;

            b->position += b->velocity * dt;

            // Rotation Matrix update mapping angular velocity skew
            G3D::Matrix3 skew(
                 0,                 -b->angularVelocity.z,  b->angularVelocity.y,
                 b->angularVelocity.z,  0,                 -b->angularVelocity.x,
                -b->angularVelocity.y,  b->angularVelocity.x,  0
            );
            b->orientation += skew * b->orientation * dt;
            b->orientation.orthogonalize();

            b->computeInertia();
            b->updateSleepingState(dt);

            b->force = G3D::Vector3::zero();
            b->torque = G3D::Vector3::zero();
        }
    }
};

// ============================================================================
// 7. EXPANDED JOINT REPRESENTATIONS (MOTORS, SPRINGS, AND SLIDERS)
// ============================================================================

struct MotorizedHinge {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;
    G3D::Vector3 localAxis; // The spin axle

    float targetVelocity;
    float maxMotorForce;
    float motorImpulseAccumulator;

    // Solver cache variables
    G3D::Vector3 rA;
    G3D::Vector3 rB;
    G3D::Vector3 worldAxis;
    float motorMass;

    MotorizedHinge() : 
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        localAxis(G3D::Vector3::unitY()), targetVelocity(0.0f), maxMotorForce(0.0f),
        motorImpulseAccumulator(0.0f), rA(G3D::Vector3::zero()), rB(G3D::Vector3::zero()),
        worldAxis(G3D::Vector3::unitY()), motorMass(0.0f) {}
};

struct PrismaticSlider {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;
    G3D::Vector3 localAxis; // Axis along which bodyB slides relative to bodyA

    float minLimit;
    float maxLimit;

    // Solver cached properties
    G3D::Vector3 rA;
    G3D::Vector3 rB;
    G3D::Vector3 worldAxis;
    G3D::Vector3 worldNormal1;
    G3D::Vector3 worldNormal2;
    
    float jacobianDiagLinear[2];
    float jacobianDiagLimits;
    float biasLinear[2];
    float biasLimits;

    float impulseAccumulatorLinear[2];
    float impulseAccumulatorLimits;

    PrismaticSlider() :
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        localAxis(G3D::Vector3::unitX()), minLimit(0.0f), maxLimit(5.0f),
        rA(G3D::Vector3::zero()), rB(G3D::Vector3::zero()),
        worldAxis(G3D::Vector3::unitX()), worldNormal1(G3D::Vector3::unitY()), worldNormal2(G3D::Vector3::unitZ()),
        biasLimits(0.0f), jacobianDiagLimits(0.0f), impulseAccumulatorLimits(0.0f) {
        jacobianDiagLinear[0] = jacobianDiagLinear[1] = 0.0f;
        biasLinear[0] = biasLinear[1] = 0.0f;
        impulseAccumulatorLinear[0] = impulseAccumulatorLinear[1] = 0.0f;
    }
};

struct LinearSpringDamper {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;

    float restLength;
    float stiffness; // Hooke's spring constant (k)
    float damping;   // Viscous damping coefficient (c)

    LinearSpringDamper() :
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        restLength(1.0f), stiffness(100.0f), damping(5.0f) {}

    void evaluateImplicitForces() {
        G3D::Vector3 worldAnchorA = bodyA->getTransform().toWorldSpace(localAnchorA);
        G3D::Vector3 worldAnchorB = bodyB->getTransform().toWorldSpace(localAnchorB);

        G3D::Vector3 direction = worldAnchorB - worldAnchorA;
        float currentLength = direction.length();

        if (currentLength < 0.0001f) return;
        direction.unitize();

        // Calculate Hooke's restoring spring displacement
        float displacement = currentLength - restLength;
        float springForceMag = stiffness * displacement;

        // Calculate relative structural velocity along the directional vector
        G3D::Vector3 vA = bodyA->velocity + bodyA->angularVelocity.cross(worldAnchorA - bodyA->position);
        G3D::Vector3 vB = bodyB->velocity + bodyB->angularVelocity.cross(worldAnchorB - bodyB->position);
        float relVel = (vB - vA).dot(direction);
        float dampingForceMag = damping * relVel;

        G3D::Vector3 finalForce = direction * (springForceMag + dampingForceMag);

        // Apply forces across bodies
        bodyA->applyForce(finalForce, worldAnchorA);
        bodyB->applyForce(-finalForce, worldAnchorB);
    }
};

// ============================================================================
// 8. BUOYANCY & ENVIRONMENTAL HYDRODYNAMICS SOLVER
// ============================================================================

struct WaterGridPlane {
    float waterHeight;
    float fluidDensity;
    float linearDrag;
    float angularDrag;

    WaterGridPlane() : waterHeight(0.0f), fluidDensity(1.0f), linearDrag(0.5f), angularDrag(0.5f) {}

    void applyBuoyancyForces(std::vector<RigidBody*>& bodies) {
        for (auto b : bodies) {
            if (b->isStatic || b->isSleeping) continue;

            float partHeight = 0.0f;
            float volume = 0.0f;

            if (b->shapeType == SHAPE_BOX) {
                partHeight = b->boxHalfExtents.y * 2.0f;
                volume = (b->boxHalfExtents.x * 2.0f) * (b->boxHalfExtents.y * 2.0f) * (b->boxHalfExtents.z * 2.0f);
            } else if (b->shapeType == SHAPE_SPHERE) {
                partHeight = b->radius * 2.0f;
                volume = (4.0f / 3.0f) * G3D::pif() * b->radius * b->radius * b->radius;
            } else if (b->shapeType == SHAPE_CAPSULE) {
                partHeight = b->height + (b->radius * 2.0f);
                volume = G3D::pif() * b->radius * b->radius * b->height + 
                         (4.0f / 3.0f) * G3D::pif() * b->radius * b->radius * b->radius;
            }

            float bottomY = b->position.y - (partHeight * 0.5f);
            float topY = b->position.y + (partHeight * 0.5f);

            // Submergence depth determination
            if (bottomY < waterHeight) {
                float submergedRatio = 0.0f;
                if (topY < waterHeight) {
                    submergedRatio = 1.0f; // Completely underwater
                } else {
                    submergedRatio = (waterHeight - bottomY) / partHeight; // Partially submerged
                }

                // Archimedes Principle: Force = density * displacedVolume * gravity
                float displacedVolume = volume * submergedRatio;
                float buoyancyForceMag = fluidDensity * displacedVolume * 9.81f;
                G3D::Vector3 buoyancyForce(0.0f, buoyancyForceMag, 0.0f);

                // Apply dynamic forces to center of mass
                b->force += buoyancyForce;

                // Apply viscous drag to simulate water resistance
                b->velocity *= (1.0f - linearDrag * submergedRatio * 0.01f);
                b->angularVelocity *= (1.0f - angularDrag * submergedRatio * 0.01f);
            }
        }
    }
};

// ============================================================================
// 9. RE-STITCHED AND EXPANDED CONSTRAINTS LOADER
// ============================================================================

class ReStitchedImPlicitWorld : public ImPlicitNgineWorld {
private:
    std::vector<RigidBody*> bodies;
    std::vector<Manifold> manifolds;
    std::vector<JointConstraint> joints;
    std::vector<SolverJoint> solverJoints;

    // Advanced dynamic elements vectors
    std::vector<MotorizedHinge> motors;
    std::vector<PrismaticSlider> sliders;
    std::vector<LinearSpringDamper> springs;
    WaterGridPlane waterPlane;

public:
    void addMotorizedHinge(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor, const G3D::Vector3& localAxis, float targetVel, float maxForce) {
        MotorizedHinge m;
        m.bodyA = a;
        m.bodyB = b;
        m.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        m.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        m.localAxis = localAxis;
        m.targetVelocity = targetVel;
        m.maxMotorForce = maxForce;
        motors.push_back(m);
    }

    void addPrismaticSlider(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor, const G3D::Vector3& localAxis, float minLim, float maxLim) {
        PrismaticSlider s;
        s.bodyA = a;
        s.bodyB = b;
        s.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        s.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        s.localAxis = localAxis;
        s.minLimit = minLim;
        s.maxLimit = maxLim;
        sliders.push_back(s);
    }

    void addSpring(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchorA, const G3D::Vector3& worldAnchorB, float stiffness, float damping, float restLength) {
        LinearSpringDamper s;
        s.bodyA = a;
        s.bodyB = b;
        s.localAnchorA = a->getTransform().toObjectSpace(worldAnchorA);
        s.localAnchorB = b->getTransform().toObjectSpace(worldAnchorB);
        s.stiffness = stiffness;
        s.damping = damping;
        s.restLength = restLength;
        springs.push_back(s);
    }

    void configureWater(float height, float density, float drag) {
        waterPlane.waterHeight = height;
        waterPlane.fluidDensity = density;
        waterPlane.linearDrag = drag;
    }

    void buildAdvancedJointMatrices(float dt) {
        // Setup motor matrix solver variables
        for (auto& motor : motors) {
            motor.rA = motor.bodyA->getTransform().toWorldSpace(motor.localAnchorA) - motor.bodyA->position;
            motor.rB = motor.bodyB->getTransform().toWorldSpace(motor.localAnchorB) - motor.bodyB->position;
            motor.worldAxis = motor.bodyA->orientation * motor.localAxis;

            // Effective rotational mass
            float rotInertia = motor.worldAxis.dot(motor.bodyA->invInertiaWorld * motor.worldAxis) +
                               motor.worldAxis.dot(motor.bodyB->invInertiaWorld * motor.worldAxis);
            motor.motorMass = (rotInertia > 0.0f) ? 1.0f / rotInertia : 0.0f;
        }

        // Setup prismatic slider constraints
        for (auto& s : sliders) {
            s.rA = s.bodyA->getTransform().toWorldSpace(s.localAnchorA) - s.bodyA->position;
            s.rB = s.bodyB->getTransform().toWorldSpace(s.localAnchorB) - s.bodyB->position;
            s.worldAxis = s.bodyA->orientation * s.localAxis;

            // Generate perpendicular constraint axes to restrict motion only on sliding axis
            s.worldAxis.getCoordinateSystem(s.worldNormal1, s.worldNormal2);

            G3D::Vector3 currentAnchorA = s.bodyA->position + s.rA;
            G3D::Vector3 currentAnchorB = s.bodyB->position + s.rB;
            G3D::Vector3 delta = currentAnchorB - currentAnchorA;

            // Lock the 2 lateral coordinate axes
            G3D::Vector3 lateralAxes[2] = { s.worldNormal1, s.worldNormal2 };
            for (int i = 0; i < 2; ++i) {
                G3D::Vector3 rA_cross_N = s.rA.cross(lateralAxes[i]);
                G3D::Vector3 rB_cross_N = s.rB.cross(lateralAxes[i]);

                float invMassSum = s.bodyA->invMass + s.bodyB->invMass;
                float rotSum = rA_cross_N.dot(s.bodyA->invInertiaWorld * rA_cross_N) +
                               rB_cross_N.dot(s.bodyB->invInertiaWorld * rB_cross_N);

                s.jacobianDiagLinear[i] = 1.0f / (invMassSum + rotSum);
                s.biasLinear[i] = -(0.2f / dt) * delta.dot(lateralAxes[i]);
            }

            // Handle slider range limits constraint
            float projDist = delta.dot(s.worldAxis);
            if (projDist < s.minLimit) {
                G3D::Vector3 rA_cross_axis = s.rA.cross(s.worldAxis);
                G3D::Vector3 rB_cross_axis = s.rB.cross(s.worldAxis);
                float rotSum = rA_cross_axis.dot(s.bodyA->invInertiaWorld * rA_cross_axis) +
                               rB_cross_axis.dot(s.bodyB->invInertiaWorld * rB_cross_axis);

                s.jacobianDiagLimits = 1.0f / (s.bodyA->invMass + s.bodyB->invMass + rotSum);
                s.biasLimits = -(0.2f / dt) * (projDist - s.minLimit);
            } else if (projDist > s.maxLimit) {
                G3D::Vector3 rA_cross_axis = s.rA.cross(s.worldAxis);
                G3D::Vector3 rB_cross_axis = s.rB.cross(s.worldAxis);
                float rotSum = rA_cross_axis.dot(s.bodyA->invInertiaWorld * rA_cross_axis) +
                               rB_cross_axis.dot(s.bodyB->invInertiaWorld * rB_cross_axis);

                s.jacobianDiagLimits = 1.0f / (s.bodyA->invMass + s.bodyB->invMass + rotSum);
                s.biasLimits = -(0.2f / dt) * (projDist - s.maxLimit);
            } else {
                s.jacobianDiagLimits = 0.0f;
                s.biasLimits = 0.0f;
            }
        }
    }

    void loadAdvancedConstraints(float dt) {
        solverJoints.clear();

        // 1. Load linear springs
        for (auto& spring : springs) {
            spring.evaluateImplicitForces();
        }

        // 2. Load motorized hinge constraint rows
        for (auto& motor : motors) {
            SolverJoint sJoint;
            sJoint.bodyA = motor.bodyA;
            sJoint.bodyB = motor.bodyB;
            sJoint.rA = motor.rA;
            sJoint.rB = motor.rB;
            sJoint.normal = motor.worldAxis;
            sJoint.jDiagonal = motor.motorMass;
            
            // Motor equation bias targets velocity rather than position correction
            sJoint.bias = motor.targetVelocity;
            sJoint.limitLower = -motor.maxMotorForce * dt;
            sJoint.limitUpper = motor.maxMotorForce * dt;
            sJoint.appliedImpulse = motor.motorImpulseAccumulator;
            solverJoints.push_back(sJoint);
        }

        // 3. Load prismatic sliders constraint rows
        for (auto& s : sliders) {
            // Lock lateral dimensions
            for (int r = 0; r < 2; ++r) {
                SolverJoint latJoint;
                latJoint.bodyA = s.bodyA;
                latJoint.bodyB = s.bodyB;
                latJoint.rA = s.rA;
                latJoint.rB = s.rB;
                latJoint.normal = (r == 0) ? s.worldNormal1 : s.worldNormal2;
                latJoint.jDiagonal = s.jacobianDiagLinear[r];
                latJoint.bias = s.biasLinear[r];
                latJoint.limitLower = -FLT_MAX;
                latJoint.limitUpper = FLT_MAX;
                latJoint.appliedImpulse = s.impulseAccumulatorLinear[r];
                solverJoints.push_back(latJoint);
            }

            // Lock boundaries if active
            if (s.jacobianDiagLimits > 0.0f) {
                SolverJoint limJoint;
                limJoint.bodyA = s.bodyA;
                limJoint.bodyB = s.bodyB;
                limJoint.rA = s.rA;
                limJoint.rB = s.rB;
                limJoint.normal = s.worldAxis;
                limJoint.jDiagonal = s.jacobianDiagLimits;
                limJoint.bias = s.biasLimits;
                limJoint.limitLower = -FLT_MAX;
                limJoint.limitUpper = FLT_MAX;
                limJoint.appliedImpulse = s.impulseAccumulatorLimits;
                solverJoints.push_back(limJoint);
            }
        }
    }

    void step(float dt) override {
        // 1. Evaluate hydrostatic buoyancy forces
        waterPlane.applyBuoyancyForces(bodies);

        // 2. Setup internal matrix tables
        buildAdvancedJointMatrices(dt);
        loadAdvancedConstraints(dt);

        // 3. Solve LCP systems using inherited PGS
        ImPlicitNgineWorld::step(dt);

        // 4. Update dynamic variables caching inside advanced vectors
        size_t offset = 0;
        for (auto& motor : motors) {
            motor.motorImpulseAccumulator = solverJoints[offset++].appliedImpulse;
        }
        for (auto& s : sliders) {
            s.impulseAccumulatorLinear[0] = solverJoints[offset++].appliedImpulse;
            s.impulseAccumulatorLinear[1] = solverJoints[offset++].appliedImpulse;
            if (s.jacobianDiagLimits > 0.0f) {
                s.impulseAccumulatorLimits = solverJoints[offset++].appliedImpulse;
            }
        }
    }
};

// ============================================================================
// 7. EXPANDED JOINT REPRESENTATIONS (MOTORS, SPRINGS, AND SLIDERS)
// ============================================================================

struct MotorizedHinge {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;
    G3D::Vector3 localAxis; // The spin axle

    float targetVelocity;
    float maxMotorForce;
    float motorImpulseAccumulator;

    // Solver cache variables
    G3D::Vector3 rA;
    G3D::Vector3 rB;
    G3D::Vector3 worldAxis;
    float motorMass;

    MotorizedHinge() : 
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        localAxis(G3D::Vector3::unitY()), targetVelocity(0.0f), maxMotorForce(0.0f),
        motorImpulseAccumulator(0.0f), rA(G3D::Vector3::zero()), rB(G3D::Vector3::zero()),
        worldAxis(G3D::Vector3::unitY()), motorMass(0.0f) {}
};

struct PrismaticSlider {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;
    G3D::Vector3 localAxis; // Axis along which bodyB slides relative to bodyA

    float minLimit;
    float maxLimit;

    // Solver cached properties
    G3D::Vector3 rA;
    G3D::Vector3 rB;
    G3D::Vector3 worldAxis;
    G3D::Vector3 worldNormal1;
    G3D::Vector3 worldNormal2;
    
    float jacobianDiagLinear[2];
    float jacobianDiagLimits;
    float biasLinear[2];
    float biasLimits;

    float impulseAccumulatorLinear[2];
    float impulseAccumulatorLimits;

    PrismaticSlider() :
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        localAxis(G3D::Vector3::unitX()), minLimit(0.0f), maxLimit(5.0f),
        rA(G3D::Vector3::zero()), rB(G3D::Vector3::zero()),
        worldAxis(G3D::Vector3::unitX()), worldNormal1(G3D::Vector3::unitY()), worldNormal2(G3D::Vector3::unitZ()),
        biasLimits(0.0f), jacobianDiagLimits(0.0f), impulseAccumulatorLimits(0.0f) {
        jacobianDiagLinear[0] = jacobianDiagLinear[1] = 0.0f;
        biasLinear[0] = biasLinear[1] = 0.0f;
        impulseAccumulatorLinear[0] = impulseAccumulatorLinear[1] = 0.0f;
    }
};

struct LinearSpringDamper {
    RigidBody* bodyA;
    RigidBody* bodyB;

    G3D::Vector3 localAnchorA;
    G3D::Vector3 localAnchorB;

    float restLength;
    float stiffness; // Hooke's spring constant (k)
    float damping;   // Viscous damping coefficient (c)

    LinearSpringDamper() :
        bodyA(nullptr), bodyB(nullptr),
        localAnchorA(G3D::Vector3::zero()), localAnchorB(G3D::Vector3::zero()),
        restLength(1.0f), stiffness(100.0f), damping(5.0f) {}

    void evaluateImplicitForces() {
        G3D::Vector3 worldAnchorA = bodyA->getTransform().toWorldSpace(localAnchorA);
        G3D::Vector3 worldAnchorB = bodyB->getTransform().toWorldSpace(localAnchorB);

        G3D::Vector3 direction = worldAnchorB - worldAnchorA;
        float currentLength = direction.length();

        if (currentLength < 0.0001f) return;
        direction.unitize();

        // Calculate Hooke's restoring spring displacement
        float displacement = currentLength - restLength;
        float springForceMag = stiffness * displacement;

        // Calculate relative structural velocity along the directional vector
        G3D::Vector3 vA = bodyA->velocity + bodyA->angularVelocity.cross(worldAnchorA - bodyA->position);
        G3D::Vector3 vB = bodyB->velocity + bodyB->angularVelocity.cross(worldAnchorB - bodyB->position);
        float relVel = (vB - vA).dot(direction);
        float dampingForceMag = damping * relVel;

        G3D::Vector3 finalForce = direction * (springForceMag + dampingForceMag);

        // Apply forces across bodies
        bodyA->applyForce(finalForce, worldAnchorA);
        bodyB->applyForce(-finalForce, worldAnchorB);
    }
};

// ============================================================================
// 8. BUOYANCY & ENVIRONMENTAL HYDRODYNAMICS SOLVER
// ============================================================================

struct WaterGridPlane {
    float waterHeight;
    float fluidDensity;
    float linearDrag;
    float angularDrag;

    WaterGridPlane() : waterHeight(0.0f), fluidDensity(1.0f), linearDrag(0.5f), angularDrag(0.5f) {}

    void applyBuoyancyForces(std::vector<RigidBody*>& bodies) {
        for (auto b : bodies) {
            if (b->isStatic || b->isSleeping) continue;

            float partHeight = 0.0f;
            float volume = 0.0f;

            if (b->shapeType == SHAPE_BOX) {
                partHeight = b->boxHalfExtents.y * 2.0f;
                volume = (b->boxHalfExtents.x * 2.0f) * (b->boxHalfExtents.y * 2.0f) * (b->boxHalfExtents.z * 2.0f);
            } else if (b->shapeType == SHAPE_SPHERE) {
                partHeight = b->radius * 2.0f;
                volume = (4.0f / 3.0f) * G3D::pif() * b->radius * b->radius * b->radius;
            } else if (b->shapeType == SHAPE_CAPSULE) {
                partHeight = b->height + (b->radius * 2.0f);
                volume = G3D::pif() * b->radius * b->radius * b->height + 
                         (4.0f / 3.0f) * G3D::pif() * b->radius * b->radius * b->radius;
            }

            float bottomY = b->position.y - (partHeight * 0.5f);
            float topY = b->position.y + (partHeight * 0.5f);

            // Submergence depth determination
            if (bottomY < waterHeight) {
                float submergedRatio = 0.0f;
                if (topY < waterHeight) {
                    submergedRatio = 1.0f; // Completely underwater
                } else {
                    submergedRatio = (waterHeight - bottomY) / partHeight; // Partially submerged
                }

                // Archimedes Principle: Force = density * displacedVolume * gravity
                float displacedVolume = volume * submergedRatio;
                float buoyancyForceMag = fluidDensity * displacedVolume * 9.81f;
                G3D::Vector3 buoyancyForce(0.0f, buoyancyForceMag, 0.0f);

                // Apply dynamic forces to center of mass
                b->force += buoyancyForce;

                // Apply viscous drag to simulate water resistance
                b->velocity *= (1.0f - linearDrag * submergedRatio * 0.01f);
                b->angularVelocity *= (1.0f - angularDrag * submergedRatio * 0.01f);
            }
        }
    }
};

// ============================================================================
// 9. RE-STITCHED AND EXPANDED CONSTRAINTS LOADER
// ============================================================================

class ReStitchedImPlicitWorld : public ImPlicitNgineWorld {
private:
    std::vector<RigidBody*> bodies;
    std::vector<Manifold> manifolds;
    std::vector<JointConstraint> joints;
    std::vector<SolverJoint> solverJoints;

    // Advanced dynamic elements vectors
    std::vector<MotorizedHinge> motors;
    std::vector<PrismaticSlider> sliders;
    std::vector<LinearSpringDamper> springs;
    WaterGridPlane waterPlane;

public:
    void addMotorizedHinge(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor, const G3D::Vector3& localAxis, float targetVel, float maxForce) {
        MotorizedHinge m;
        m.bodyA = a;
        m.bodyB = b;
        m.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        m.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        m.localAxis = localAxis;
        m.targetVelocity = targetVel;
        m.maxMotorForce = maxForce;
        motors.push_back(m);
    }

    void addPrismaticSlider(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchor, const G3D::Vector3& localAxis, float minLim, float maxLim) {
        PrismaticSlider s;
        s.bodyA = a;
        s.bodyB = b;
        s.localAnchorA = a->getTransform().toObjectSpace(worldAnchor);
        s.localAnchorB = b->getTransform().toObjectSpace(worldAnchor);
        s.localAxis = localAxis;
        s.minLimit = minLim;
        s.maxLimit = maxLim;
        sliders.push_back(s);
    }

    void addSpring(RigidBody* a, RigidBody* b, const G3D::Vector3& worldAnchorA, const G3D::Vector3& worldAnchorB, float stiffness, float damping, float restLength) {
        LinearSpringDamper s;
        s.bodyA = a;
        s.bodyB = b;
        s.localAnchorA = a->getTransform().toObjectSpace(worldAnchorA);
        s.localAnchorB = b->getTransform().toObjectSpace(worldAnchorB);
        s.stiffness = stiffness;
        s.damping = damping;
        s.restLength = restLength;
        springs.push_back(s);
    }

    void configureWater(float height, float density, float drag) {
        waterPlane.waterHeight = height;
        waterPlane.fluidDensity = density;
        waterPlane.linearDrag = drag;
    }

    void buildAdvancedJointMatrices(float dt) {
        // Setup motor matrix solver variables
        for (auto& motor : motors) {
            motor.rA = motor.bodyA->getTransform().toWorldSpace(motor.localAnchorA) - motor.bodyA->position;
            motor.rB = motor.bodyB->getTransform().toWorldSpace(motor.localAnchorB) - motor.bodyB->position;
            motor.worldAxis = motor.bodyA->orientation * motor.localAxis;

            // Effective rotational mass
            float rotInertia = motor.worldAxis.dot(motor.bodyA->invInertiaWorld * motor.worldAxis) +
                               motor.worldAxis.dot(motor.bodyB->invInertiaWorld * motor.worldAxis);
            motor.motorMass = (rotInertia > 0.0f) ? 1.0f / rotInertia : 0.0f;
        }

        // Setup prismatic slider constraints
        for (auto& s : sliders) {
            s.rA = s.bodyA->getTransform().toWorldSpace(s.localAnchorA) - s.bodyA->position;
            s.rB = s.bodyB->getTransform().toWorldSpace(s.localAnchorB) - s.bodyB->position;
            s.worldAxis = s.bodyA->orientation * s.localAxis;

            // Generate perpendicular constraint axes to restrict motion only on sliding axis
            s.worldAxis.getCoordinateSystem(s.worldNormal1, s.worldNormal2);

            G3D::Vector3 currentAnchorA = s.bodyA->position + s.rA;
            G3D::Vector3 currentAnchorB = s.bodyB->position + s.rB;
            G3D::Vector3 delta = currentAnchorB - currentAnchorA;

            // Lock the 2 lateral coordinate axes
            G3D::Vector3 lateralAxes[2] = { s.worldNormal1, s.worldNormal2 };
            for (int i = 0; i < 2; ++i) {
                G3D::Vector3 rA_cross_N = s.rA.cross(lateralAxes[i]);
                G3D::Vector3 rB_cross_N = s.rB.cross(lateralAxes[i]);

                float invMassSum = s.bodyA->invMass + s.bodyB->invMass;
                float rotSum = rA_cross_N.dot(s.bodyA->invInertiaWorld * rA_cross_N) +
                               rB_cross_N.dot(s.bodyB->invInertiaWorld * rB_cross_N);

                s.jacobianDiagLinear[i] = 1.0f / (invMassSum + rotSum);
                s.biasLinear[i] = -(0.2f / dt) * delta.dot(lateralAxes[i]);
            }

            // Handle slider range limits constraint
            float projDist = delta.dot(s.worldAxis);
            if (projDist < s.minLimit) {
                G3D::Vector3 rA_cross_axis = s.rA.cross(s.worldAxis);
                G3D::Vector3 rB_cross_axis = s.rB.cross(s.worldAxis);
                float rotSum = rA_cross_axis.dot(s.bodyA->invInertiaWorld * rA_cross_axis) +
                               rB_cross_axis.dot(s.bodyB->invInertiaWorld * rB_cross_axis);

                s.jacobianDiagLimits = 1.0f / (s.bodyA->invMass + s.bodyB->invMass + rotSum);
                s.biasLimits = -(0.2f / dt) * (projDist - s.minLimit);
            } else if (projDist > s.maxLimit) {
                G3D::Vector3 rA_cross_axis = s.rA.cross(s.worldAxis);
                G3D::Vector3 rB_cross_axis = s.rB.cross(s.worldAxis);
                float rotSum = rA_cross_axis.dot(s.bodyA->invInertiaWorld * rA_cross_axis) +
                               rB_cross_axis.dot(s.bodyB->invInertiaWorld * rB_cross_axis);

                s.jacobianDiagLimits = 1.0f / (s.bodyA->invMass + s.bodyB->invMass + rotSum);
                s.biasLimits = -(0.2f / dt) * (projDist - s.maxLimit);
            } else {
                s.jacobianDiagLimits = 0.0f;
                s.biasLimits = 0.0f;
            }
        }
    }

    void loadAdvancedConstraints(float dt) {
        solverJoints.clear();

        // 1. Load linear springs
        for (auto& spring : springs) {
            spring.evaluateImplicitForces();
        }

        // 2. Load motorized hinge constraint rows
        for (auto& motor : motors) {
            SolverJoint sJoint;
            sJoint.bodyA = motor.bodyA;
            sJoint.bodyB = motor.bodyB;
            sJoint.rA = motor.rA;
            sJoint.rB = motor.rB;
            sJoint.normal = motor.worldAxis;
            sJoint.jDiagonal = motor.motorMass;
            
            // Motor equation bias targets velocity rather than position correction
            sJoint.bias = motor.targetVelocity;
            sJoint.limitLower = -motor.maxMotorForce * dt;
            sJoint.limitUpper = motor.maxMotorForce * dt;
            sJoint.appliedImpulse = motor.motorImpulseAccumulator;
            solverJoints.push_back(sJoint);
        }

        // 3. Load prismatic sliders constraint rows
        for (auto& s : sliders) {
            // Lock lateral dimensions
            for (int r = 0; r < 2; ++r) {
                SolverJoint latJoint;
                latJoint.bodyA = s.bodyA;
                latJoint.bodyB = s.bodyB;
                latJoint.rA = s.rA;
                latJoint.rB = s.rB;
                latJoint.normal = (r == 0) ? s.worldNormal1 : s.worldNormal2;
                latJoint.jDiagonal = s.jacobianDiagLinear[r];
                latJoint.bias = s.biasLinear[r];
                latJoint.limitLower = -FLT_MAX;
                latJoint.limitUpper = FLT_MAX;
                latJoint.appliedImpulse = s.impulseAccumulatorLinear[r];
                solverJoints.push_back(latJoint);
            }

            // Lock boundaries if active
            if (s.jacobianDiagLimits > 0.0f) {
                SolverJoint limJoint;
                limJoint.bodyA = s.bodyA;
                limJoint.bodyB = s.bodyB;
                limJoint.rA = s.rA;
                limJoint.rB = s.rB;
                limJoint.normal = s.worldAxis;
                limJoint.jDiagonal = s.jacobianDiagLimits;
                limJoint.bias = s.biasLimits;
                limJoint.limitLower = -FLT_MAX;
                limJoint.limitUpper = FLT_MAX;
                limJoint.appliedImpulse = s.impulseAccumulatorLimits;
                solverJoints.push_back(limJoint);
            }
        }
    }

    void step(float dt) override {
        // 1. Evaluate hydrostatic buoyancy forces
        waterPlane.applyBuoyancyForces(bodies);

        // 2. Setup internal matrix tables
        buildAdvancedJointMatrices(dt);
        loadAdvancedConstraints(dt);

        // 3. Solve LCP systems using inherited PGS
        ImPlicitNgineWorld::step(dt);

        // 4. Update dynamic variables caching inside advanced vectors
        size_t offset = 0;
        for (auto& motor : motors) {
            motor.motorImpulseAccumulator = solverJoints[offset++].appliedImpulse;
        }
        for (auto& s : sliders) {
            s.impulseAccumulatorLinear[0] = solverJoints[offset++].appliedImpulse;
            s.impulseAccumulatorLinear[1] = solverJoints[offset++].appliedImpulse;
            if (s.jacobianDiagLimits > 0.0f) {
                s.impulseAccumulatorLimits = solverJoints[offset++].appliedImpulse;
            }
        }
    }
};

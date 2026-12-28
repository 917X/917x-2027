// The 3D world on Jolt Physics. See physics3d.h.
#include "physics3d.h"

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/GearConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <set>
#include <memory>
#include <sstream>

namespace rwsim {
namespace p3 {
bool tryGrip();
namespace {

using namespace JPH;

const double PI = 3.14159265358979323846;
const double IN = 0.0254;  // meters per inch
const double G = 9.81;

// ============================================================================
// GAME OBJECT GEOMETRY (game manual Appendix A drawings, inches)
// ============================================================================
// A pin: two halves meeting at a hexagonal collar. Bottom 2.35 across, collar 3.16 (2.93 up), tip 1.40 (6.50 up)
const double PIN_H = 6.50, PIN_BOTTOM_R = 1.175, PIN_COLLAR_Z = 2.93, PIN_COLLAR_TOP = 3.13, PIN_COLLAR_R = 1.58,
             PIN_TIP_R = 0.70, PIN_STRAIGHT = 0.64;
const double PIN_MASS_KG = 0.06;  // GUESS
// A cup: an hourglass shell, open both ends: 3.16 across at the ends, 2.32 at the waist, 6.48 tall
const double CUP_H = 6.48, CUP_END_R = 1.58, CUP_WAIST_R = 1.16, CUP_WAIST_Z = 3.24, CUP_WALL = 0.07;
const double CUP_MASS_KG = 0.05;  // GUESS
// Goals: octagonal, 5.61 across at the base, 3.49 at the top; the top 3.25 tapers. Alliance goals are just the taper,
// neutral ones stand on a 2.52 base, the center one on 5.52. A 2.37-across opening at the top, GUESS 3.0 deep
const double GOAL_BASE_A = 2.805, GOAL_TOP_A = 1.745, GOAL_TAPER = 3.25, GOAL_HOLE_R = 1.19, GOAL_HOLE_DEPTH = 3.0;
// Nesting (the field CAD's pin-in-cup stacks): a pin's half sinks into a cup's half, collar at the rim - the pin's
// middle PIN_OVER_CUP over the cup's, and a cup sat on a pin the same.  A pin in a goal sits with its collar on the rim
const double CUP_HALF = 3.24, PIN_OVER_CUP = 3.346, PIN_IN_GOAL = 0.1;
// A piece let go this close over where it nests slides in (the pieces' tapered ends lead it in)
const double SEAT_SIDEWAYS = 0.75, SEAT_BELOW = 0.6, SEAT_ABOVE = 4.5;
// Loader: a chute 4.02 x 3.74 outside, 3.39 inside, 22.97 tall, open toward the field for the bottom 11.85
const double LOADER_W = 4.02, LOADER_D = 3.74, LOADER_IN = 3.39, LOADER_H = 22.97, LOADER_OPENING = 11.85;
const double WALL_H = 11.54, WALL_T = 2.0;

// ============================================================================
// JOLT PLUMBING
// ============================================================================
// Static field pieces made of triangle meshes (goals, loaders, toggles) have no inside: a robot part pushed through
// one gets pushed further in, and the robot down through the floor. So pins and cups hit the exact mesh (L_FINE: the
// goal's hole, the loader's open chute), and the robot hits a solid stand-in (L_SOLID: convex hulls)
enum Layer : ObjectLayer { L_STATIC = 0, L_OBJECT = 1, L_ROBOT = 2, L_FINE = 3, L_SOLID = 4, L_COUNT = 5 };
inline bool isStatic(ObjectLayer layer) { return layer == L_STATIC || layer == L_FINE || layer == L_SOLID; }

class BroadPhaseLayers final : public BroadPhaseLayerInterface {
 public:
  uint GetNumBroadPhaseLayers() const override { return 2; }
  BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer) const override { return BroadPhaseLayer(isStatic(layer) ? 0 : 1); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
  const char* GetBroadPhaseLayerName(BroadPhaseLayer layer) const override { return layer.GetValue() == 0 ? "static" : "moving"; }
#endif
};
class ObjectVsBroadPhase final : public ObjectVsBroadPhaseLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer, BroadPhaseLayer bp) const override { return !isStatic(layer) || bp.GetValue() != 0; }
};
class ObjectPairs final : public ObjectLayerPairFilter {
 public:
  bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override {
    if (isStatic(a) && isStatic(b)) return false;
    if ((a == L_FINE && b == L_ROBOT) || (a == L_ROBOT && b == L_FINE)) return false;
    if ((a == L_SOLID && b != L_ROBOT) || (b == L_SOLID && a != L_ROBOT)) return false;
    return true;
  }
};
class NotRobot final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer != L_ROBOT; }
};
class RobotOnly final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer == L_ROBOT; }
};
// What a pin or cup can't pass through: the floor, walls, the goals' and loaders' meshes, other pieces
class PieceBlockers final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer == L_STATIC || layer == L_FINE || layer == L_OBJECT; }
};
// What the robot can't pass through: the floor, walls, the field pieces' solid stand-ins, pins and cups
class RobotBlockers final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer == L_STATIC || layer == L_SOLID || layer == L_OBJECT; }
};
// The robot's parts one of them collides with (their collision groups: buildRobot)
class RobotParts final : public BodyFilter {
 public:
  RobotParts(BodyID self, const CollisionGroup& group) : self(self), group(group) {}
  bool ShouldCollide(const BodyID& id) const override { return id != self; }
  bool ShouldCollideLocked(const Body& body) const override { return body.GetCollisionGroup().CanCollide(group); }
  BodyID self;
  CollisionGroup group;
};
// Every body but these
class AllBut final : public BodyFilter {
 public:
  std::vector<BodyID> skip;
  bool ShouldCollide(const BodyID& id) const override { return std::find(skip.begin(), skip.end(), id) == skip.end(); }
};
// What moves: pins, cups and the robot
class MovingOnly final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer == L_OBJECT || layer == L_ROBOT; }
};

// What each body is, for contacts and the replay
// K_WHEEL: the robot's wheels and omni rollers, which grip what they roll on; the rest of the robot is K_ROBOT
enum Kind { K_FLOOR, K_WALL, K_GOAL, K_LOADER, K_TOGGLE, K_PIN, K_CUP, K_ROBOT, K_WHEEL };
const char* kindName(Kind k) {
  static const char* names[] = {"floor", "wall", "goal", "loader", "toggle", "pin", "cup", "robot", "wheel"};
  return names[k];
}
bool robotKind(Kind k) { return k == K_ROBOT || k == K_WHEEL; }

// A body's drawing: a mesh, colored, turned on the body by quat
struct Part { std::string mesh; std::string color; double opacity = 1; double quat[4] = {0, 0, 0, 1}; };
struct Thing {
  BodyID id;
  std::string name;
  Kind kind;
  bool is_static = false;
  bool simulated = true;  // false: drawn only (the lift's middle stage, detail 0's wheels)
  bool record = true;     // false: not in the replay (an omni wheel's rollers: the viewer draws them with their wheel)
  int drawn = -1;         // A drawn-only wheel: its index in World::drawn
  std::vector<Part> parts;
  double last[7] = {1e9, 0, 0, 0, 0, 0, 1};  // Last recorded pose
  double pose0[7] = {0, 0, 0, 0, 0, 0, 1};
  bool recorded_once = false;
};

struct Mesh { std::vector<float> positions; std::vector<uint32_t> indices; };

// A loader keeps one pin standing in the bottom of its chute, held there until the claw takes it; then the drive team
// drops in the next one. facing: the heading its open side faces
struct Loader {
  double x, y, facing;
  int team;
  int body;              // things index of the loader
  int ready = -1;        // things index of the pin waiting in it, -1 = taken
  Ref<FixedConstraint> hold;
  double spot_z = 0;     // Where that pin's bottom stands
  double taken_at = -1e9;
  double wait = 0.3;     // How long after one's taken the drive team drops in the next
  int loaded = 0;        // Match loads dropped into it so far
};
// A field toggle (TOGGLES below): the triangle turning on its axle, its brackets on the wall, and how it's set (SC4)
struct ToggleInfo {
  std::string wall;           // north, east, south, west: the wall it's on, in the code's field frame
  int body = -1, mount = -1;  // things: the triangle, its brackets
  RVec3 mount0;               // Where its brackets were made (perturbField moves them with their wall)
  Vec3 axle, along;           // The triangle's axle and its direction, in the brackets' frame (inches)
  Vec3 faces[3];              // Each face's outward normal in the triangle's own frame
  std::string colors[3];      // ...and its color
  Vec3 shown;                 // In the brackets' frame: the way the face it's set to faces (up and into the field)
  Quat rest;                  // The triangle's turn as made (seated, yellow showing)
  Ref<SixDOFConstraint> joint;
  bool touched = false;       // A robot touching it this step
  std::string set = "yellow";      // The color it's set to now (SC4), "" = none (not seated, or a robot on it)
  std::string flipped = "yellow";  // The last color it was set to
};
// A goal and its stack (SC2): a Pin nested in the goal, then a Cup nested on that Pin, a Pin in that Cup...
struct GoalInfo {
  std::string name;
  double x, y, top;
  int body = -1;           // things index of the goal
  std::vector<int> stack;  // Placed pieces, from the bottom
};

struct World {
  std::unique_ptr<TempAllocatorImpl> temp;
  std::unique_ptr<JobSystemSingleThreaded> jobs;
  BroadPhaseLayers bp_layers;
  ObjectVsBroadPhase object_vs_bp;
  ObjectPairs object_pairs;
  PhysicsSystem physics;
  std::vector<Thing> things;
  std::map<std::string, Mesh> meshes;
  std::map<uint32_t, int> by_body;  // BodyID index -> things index
  std::vector<Loader> loaders;
  std::vector<GoalInfo> goals;
  std::vector<ToggleInfo> toggles;
  // The official field's pin (field-override.bin): its two halves, for match loads
  std::vector<std::string> pin_meshes;
  bool cad_field = false;
  // A pin in its own frame: its long axis (bottom to tip) and its bottom's center (inches)
  Vec3 pin_axis = Vec3::sAxisZ(), pin_bottom = Vec3::sZero();
  double pin_length = PIN_H;
  std::vector<std::pair<double, std::string>> events;
  std::vector<std::string> frames;
  RefConst<Shape> pin_shape, cup_shape;
  // Robot
  BodyModel body;
  int chassis = -1, carriage = -1, arm = -1, claw = -1, mid = -1, toggler = -1;
  Ref<SliderConstraint> lift_joint, mid_joint;  // mid_joint: a cascade's middle stage on the chassis (lift_joint on it)
  Ref<HingeConstraint> arm_joint, claw_joint, toggler_joint;
  double toggler_turned = 0, toggler_last = 0;  // The toggler's hinge: turned since the start (rad, about the robot's x)
  Ref<FixedConstraint> grip;
  int held = -1;  // things index of the held pin
  // Hinge angles only go -180..180 and the arm swings further, so its joints count from the middle of its swing
  double arm_mid_deg = 0, claw_tilt = 0;
  double claw_tilt_sign = 1;  // Its jaws turning down (claw.tilt_*_deg +) is this way round the arm's axis
  Vec arm_pivot, claw_pivot;
  double grip_box[6] = {-1.0, 1.0, 6.0, 9.6, 5.0, 10.0};  // Claw frame at the CAD pose: x, y, z ranges
  Vec claw_sensor = {0, 5.3, 7.5};
  double robot_mass = 5.67, robot_inertia_z = 0.1;
  double heading = 0, last_yaw = 0;
  bool touching_wall = false;
  double cad_to_robot[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  bool has_cad = false;
  WorldOptions options;
  double now = 0, next_loader_check = 0;
  int counts[2] = {0, 0};    // Pins and cups made so far, for their names
  std::vector<Part> cup_parts;          // A CAD cup's drawing, for making more (match loads)
  std::map<int, int> nested;            // pin -> the cup its bottom's nested in (a pin-and-cup combo)
  std::set<std::pair<int, int>> joined; // Welded pairs (combos, stacks): they don't push on each other
  std::vector<Ref<Constraint>> welds;
  int held_cup = -1;                    // The cup on the held pin
  int match_loads = 7;                  // Skills match loads (RSC4): pin-and-cup combos the loaders hand out
  double closing_until = 0;  // The jaws are shutting until then (0: not shutting)
  // The jaws are open. The claw's collision is the CAD's jaws, shut: 2.8 in apart, under a pin's 3.16 in collar. Open
  // they're wide of a pin or cup, so open jaws don't touch them
  bool claw_open = false;
  double time_offset = 0;    // The physics clock at the replay's 0
  double wall_shift[4] = {0, 0, 0, 0};  // Each wall out from where it should be (+y, +x, -y, -x walls), inches
  // Detail 1+: the drive wheels on their axles, the tracking wheel pods
  struct WheelBody {
    int thing, side;
    Ref<HingeConstraint> axle;
    double angle = 0, rate = 0;  // Turned on its axle (rad, + = rolling forward), and how fast
  };
  std::vector<WheelBody> wheels;
  // Detail 1: an omni wheel's rollers, all of them as one ring around its hub, sliding along the axle (the rollers
  // turning) against their bushings' drag. Put back around the hub each step: the rollers in touch change
  struct RollerRing { int ring, hub; Vec3 axle; };  // axle: in the hub's own frame
  std::vector<RollerRing> rings;
  // Detail 2: each omni roller on its own axle. Its bushing drags in proportion to the load on it, which its axle
  // carried last step: drag_m (N m per N) times that
  struct RollerAxle { Ref<HingeConstraint> hinge; double drag_m; };
  std::vector<RollerAxle> roller_axles;
  // Detail 0: the wheels drawn on the chassis, turned by the drive model (robot frame: where, the way it rolls)
  struct DrawnWheel { Vec at; Vec3 roll_axis; double radius; double angle = 0; };
  std::vector<DrawnWheel> drawn;
  std::vector<int> drawn_side;  // drawn index -> drive side (0, 1), or -1 - pod
  std::vector<std::pair<std::string, int>> wheel_nodes;  // CAD node -> things index (wheel_lf...)
  struct PodBody {
    int arm, wheel;
    Vec pivot, down_at;       // Robot frame: the hinge; where the spring pulls the wheel down
    Vec roll;                 // Robot frame: the way it measures (forward or right)
    double radius, spring_n;
    double travel = 0;        // Rolled since it was last read (in)
  };
  std::vector<PodBody> pods;
  double tire_mu = 0.9;
  std::function<double(double, double)> tile_grip;
  RandomStream piece_rng{1, "pieces"}, load_rng{1, "match loads"};
};
World* w = nullptr;

Vec3 toV(Vec v) { return Vec3(float(v.x * IN), float(v.y * IN), float(v.z * IN)); }
Vec fromV(Vec3 v) { return {v.GetX() / IN, v.GetY() / IN, v.GetZ() / IN}; }
RVec3 at(double x, double y, double z) { return RVec3(float(x * IN), float(y * IN), float(z * IN)); }
// Heading (clockwise from +y) -> rotation about z
Quat headingQuat(double heading) { return Quat::sRotation(Vec3::sAxisZ(), float(-heading)); }

void pinLine(int t, Vec& bottom, Vec& axis);  // A pin's bottom and axis, in the field
void setupLoaders();

int thingOf(const BodyID& id) {
  auto it = w->by_body.find(id.GetIndexAndSequenceNumber());
  return it == w->by_body.end() ? -1 : it->second;
}

class Contacts final : public ContactListener {
 public:
  ValidateResult OnContactValidate(const Body& a, const Body& b, RVec3Arg, const CollideShapeResult&) override {
    // A held pin rides in the claw - it doesn't push against the robot holding it. (Welded to the claw and pushing on
    // the chassis, it made forces inside the robot from nothing: one spun the robot at 800 deg/s and tipped it over)
    int ta = thingOf(a.GetID()), tb = thingOf(b.GetID());
    // The toggler's flaps are thin plastic: swept against the wall's top edge they bend over it instead of jamming
    if (w->toggler >= 0 && ta >= 0 && tb >= 0 && (ta == w->toggler || tb == w->toggler) &&
        w->things[ta == w->toggler ? tb : ta].kind == K_WALL)
      return ValidateResult::RejectContact;
    for (int carried : {w->held, w->held_cup}) {
      if (carried < 0) continue;
      int other = ta == carried ? tb : (tb == carried ? ta : -2);
      if (other >= 0 && robotKind(w->things[other].kind)) return ValidateResult::RejectContact;
    }
    // Nested pieces (a combo, a stack) sit inside each other
    if (w->joined.count({std::min(ta, tb), std::max(ta, tb)})) return ValidateResult::RejectContact;
    if (w->claw_open && (ta == w->claw || tb == w->claw) && ta >= 0 && tb >= 0) {
      Kind k = w->things[ta == w->claw ? tb : ta].kind;
      if (k == K_PIN || k == K_CUP) return ValidateResult::RejectContact;
    }
    return ValidateResult::AcceptAllContactsForThisBodyPair;
  }
  void OnContactAdded(const Body& a, const Body& b, const ContactManifold& m, ContactSettings& s) override { adjust(a, b, m, s); }
  void OnContactPersisted(const Body& a, const Body& b, const ContactManifold& m, ContactSettings& s) override { adjust(a, b, m, s); }

 private:
  static void adjust(const Body& a, const Body& b, const ContactManifold& manifold, ContactSettings& s) {
    int ta = thingOf(a.GetID()), tb = thingOf(b.GetID());
    if (ta < 0 || tb < 0) return;
    Kind ka = w->things[ta].kind, kb = w->things[tb].kind;
    // A wheel grips what it rolls on: the tiles as hard as the drive's tires do (tire_mu, times this tile's grip).
    // An omni wheel slides along its axle by its rollers turning (their own bodies, or a ring of them on a slider)
    if ((ka == K_WHEEL) != (kb == K_WHEEL)) {
      Kind other = ka == K_WHEEL ? kb : ka;
      RVec3 p = manifold.GetWorldSpaceContactPointOn1(0);
      double grip = w->tile_grip ? w->tile_grip(p.GetX() / IN, p.GetY() / IN) : 1;
      s.mCombinedFriction = float(other == K_FLOOR ? w->tire_mu * grip : 0.5);
      s.mCombinedRestitution = 0;
      if (other == K_WALL) w->touching_wall = true;
    }
    // The tires do the robot's grip on the floor (engine side): its parts slide on the floor
    if ((ka == K_ROBOT && kb == K_FLOOR) || (kb == K_ROBOT && ka == K_FLOOR)) {
      s.mCombinedFriction = 0;
      s.mCombinedRestitution = 0;
    }
    if ((ka == K_ROBOT && kb == K_WALL) || (kb == K_ROBOT && ka == K_WALL)) w->touching_wall = true;
    // A robot touching a toggle: it isn't set while it is (SC4b)
    if ((ka == K_TOGGLE && robotKind(kb)) || (kb == K_TOGGLE && robotKind(ka)))
      for (ToggleInfo& t : w->toggles)
        if (t.body == ta || t.body == tb) t.touched = true;
    // A pin or cup barely moves the robot (50-60 g against 5.7 kg). The robot's parts are boxes around the CAD's
    // parts, with pockets between them: a cup wedged in one would otherwise get squeezed and fling the robot
    bool small_a = ka == K_PIN || ka == K_CUP, small_b = kb == K_PIN || kb == K_CUP;
    if (robotKind(ka) && small_b) s.mInvMassScale1 = s.mInvInertiaScale1 = 0.1f;
    if (robotKind(kb) && small_a) s.mInvMassScale2 = s.mInvInertiaScale2 = 0.1f;
    // A match load waiting in a loader is fixed to it until the claw takes it: in contacts it's as immovable as the
    // loader. (As a 50 g piece, the robot driving into it fought its fixed constraint and the robot was flung)
    if (inLoader(ta)) s.mInvMassScale1 = s.mInvInertiaScale1 = 0;
    if (inLoader(tb)) s.mInvMassScale2 = s.mInvInertiaScale2 = 0;
  }
  static bool inLoader(int t) {
    for (const Loader& l : w->loaders) {
      if (l.ready < 0) continue;
      auto cup = w->nested.find(l.ready);
      if (t == l.ready || (cup != w->nested.end() && cup->second == t)) return true;
    }
    return false;
  }
};
Contacts contacts;

// ============================================================================
// SHAPES AND MESHES
// ============================================================================
// A ring of points around z at height z, radius r
void ring(std::vector<Vec3>& out, double r, double z, int n, double turn = 0) {
  for (int i = 0; i < n; i++) {
    double a = turn + 2 * PI * i / n;
    out.push_back(Vec3(float(r * std::cos(a) * IN), float(r * std::sin(a) * IN), float(z * IN)));
  }
}

RefConst<Shape> hull(const std::vector<Vec3>& points) {
  ConvexHullShapeSettings settings(points.data(), (int)points.size(), 0.0005f);
  ShapeSettings::ShapeResult result = settings.Create();
  if (result.HasError()) { std::fprintf(stderr, "convex hull: %s\n", result.GetError().c_str()); std::exit(2); }
  return result.Get();
}

// A solid of revolution as a triangle mesh: profile is (radius, z) from bottom to top
void addRevolved(Mesh& m, const std::vector<std::pair<double, double>>& profile, int n, bool cap_bottom, bool cap_top) {
  uint32_t base = (uint32_t)m.positions.size() / 3;
  for (auto& p : profile)
    for (int i = 0; i < n; i++) {
      double a = 2 * PI * i / n;
      m.positions.insert(m.positions.end(), {float(p.first * std::cos(a)), float(p.first * std::sin(a)), float(p.second)});
    }
  for (size_t r = 0; r + 1 < profile.size(); r++)
    for (int i = 0; i < n; i++) {
      uint32_t a = base + uint32_t(r * n + i), b = base + uint32_t(r * n + (i + 1) % n);
      uint32_t c = a + n, d = b + n;
      m.indices.insert(m.indices.end(), {a, b, d, a, d, c});
    }
  auto cap = [&](size_t r, double z, bool up) {
    uint32_t center = (uint32_t)m.positions.size() / 3;
    m.positions.insert(m.positions.end(), {0.f, 0.f, float(z)});
    for (int i = 0; i < n; i++) {
      uint32_t a = base + uint32_t(r * n + i), b = base + uint32_t(r * n + (i + 1) % n);
      if (up) m.indices.insert(m.indices.end(), {center, a, b});
      else m.indices.insert(m.indices.end(), {center, b, a});
    }
  };
  if (cap_bottom) cap(0, profile.front().second, false);
  if (cap_top) cap(profile.size() - 1, profile.back().second, true);
}

void addBoxMesh(Mesh& m, double cx, double cy, double cz, double hx, double hy, double hz) {
  uint32_t base = (uint32_t)m.positions.size() / 3;
  for (int i = 0; i < 8; i++)
    m.positions.insert(m.positions.end(), {float(cx + (i & 1 ? hx : -hx)), float(cy + (i & 2 ? hy : -hy)), float(cz + (i & 4 ? hz : -hz))});
  const uint32_t f[36] = {0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5};
  for (uint32_t i : f) m.indices.push_back(base + i);
}

std::vector<std::pair<double, double>> pinProfile(bool lower) {
  if (lower) return {{PIN_BOTTOM_R, 0}, {PIN_BOTTOM_R, PIN_STRAIGHT}, {PIN_COLLAR_R, PIN_COLLAR_Z}, {PIN_COLLAR_R, PIN_COLLAR_TOP}};
  return {{PIN_COLLAR_R, PIN_COLLAR_TOP}, {PIN_TIP_R, PIN_H}};
}

RefConst<Shape> makePinShape() {
  StaticCompoundShapeSettings compound;
  for (int half = 0; half < 2; half++) {
    std::vector<Vec3> points;
    for (auto& p : pinProfile(half == 0)) ring(points, p.first, p.second, 12);
    compound.AddShape(Vec3::sZero(), Quat::sIdentity(), hull(points));
  }
  ShapeSettings::ShapeResult result = compound.Create();
  return result.Get();
}

// The cup's shell as a ring of convex slabs per half, so a pin can go inside it
RefConst<Shape> makeCupShape() {
  StaticCompoundShapeSettings compound;
  const int n = 12;
  const double halves[2][2][2] = {{{CUP_END_R, 0}, {CUP_WAIST_R, CUP_WAIST_Z}}, {{CUP_WAIST_R, CUP_WAIST_Z}, {CUP_END_R, CUP_H}}};
  for (auto& half : halves) {
    for (int i = 0; i < n; i++) {
      std::vector<Vec3> points;
      double a0 = 2 * PI * i / n, a1 = 2 * PI * (i + 1) / n;
      for (auto& p : half)
        for (double r : {p[0], p[0] - CUP_WALL})
          for (double a : {a0, a1}) points.push_back(Vec3(float(r * std::cos(a) * IN), float(r * std::sin(a) * IN), float(p[1] * IN)));
      compound.AddShape(Vec3::sZero(), Quat::sIdentity(), hull(points));
    }
  }
  return compound.Create().Get();
}

// An octagon's radius toward angle a (flats facing the axes)
double octagonRadius(double apothem, double a) {
  double sector = PI / 4;
  double rel = std::fmod(a + sector / 2 + 8 * PI, sector) - sector / 2;
  return apothem / std::cos(rel);
}

// A goal as a triangle mesh (inches, origin on the floor at its center): octagonal outside, round hole in the top
Mesh goalMesh(double base_height) {
  Mesh m;
  const int n = 32;
  double top = base_height + GOAL_TAPER;
  auto vertex = [&](double r_apothem, double z, int i, bool round) {
    double a = 2 * PI * i / n;
    double r = round ? r_apothem : octagonRadius(r_apothem, a);
    m.positions.insert(m.positions.end(), {float(r * std::cos(a)), float(r * std::sin(a)), float(z)});
  };
  // Rings: outside base, outside taper start, outside top, hole top, hole bottom
  struct RingSpec { double r; double z; bool round; };
  std::vector<RingSpec> rings = {{GOAL_BASE_A, 0, false}};
  if (base_height > 0) rings.push_back({GOAL_BASE_A, base_height, false});
  rings.push_back({GOAL_TOP_A, top, false});
  rings.push_back({GOAL_HOLE_R, top, true});
  rings.push_back({GOAL_HOLE_R, top - GOAL_HOLE_DEPTH, true});
  for (auto& r : rings)
    for (int i = 0; i < n; i++) vertex(r.r, r.z, i, r.round);
  for (size_t r = 0; r + 1 < rings.size(); r++)
    for (int i = 0; i < n; i++) {
      uint32_t a = uint32_t(r * n + i), b = uint32_t(r * n + (i + 1) % n), c = a + n, d = b + n;
      m.indices.insert(m.indices.end(), {a, b, d, a, d, c});  // Outward/upward-facing for the outside and top
    }
  // Hole floor (facing up)
  uint32_t center = (uint32_t)m.positions.size() / 3;
  m.positions.insert(m.positions.end(), {0.f, 0.f, float(top - GOAL_HOLE_DEPTH)});
  uint32_t last = uint32_t((rings.size() - 1) * n);
  for (int i = 0; i < n; i++) m.indices.insert(m.indices.end(), {center, last + uint32_t(i), last + (i + 1) % n});
  return m;
}

RefConst<Shape> meshShape(const Mesh& m) {
  TriangleList triangles;
  for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
    auto p = [&](uint32_t k) { return Float3(float(m.positions[k * 3] * IN), float(m.positions[k * 3 + 1] * IN), float(m.positions[k * 3 + 2] * IN)); };
    triangles.push_back(Triangle(p(m.indices[i]), p(m.indices[i + 1]), p(m.indices[i + 2])));
  }
  MeshShapeSettings settings(triangles);
  ShapeSettings::ShapeResult result = settings.Create();
  if (result.HasError()) { std::fprintf(stderr, "mesh: %s\n", result.GetError().c_str()); std::exit(2); }
  return result.Get();
}

// A convex hull around points (inches); a compound of hulls for several groups
RefConst<Shape> hullOf(const std::vector<std::vector<Vec3>>& groups) {
  StaticCompoundShapeSettings compound;
  int used = 0;
  RefConst<Shape> single;
  for (const auto& g : groups) {
    if (g.size() < 4) continue;
    Array<Vec3> points;
    for (const Vec3& p : g) points.push_back(p * float(IN));
    ShapeSettings::ShapeResult r = ConvexHullShapeSettings(points.data(), (int)points.size(), 0.0005f).Create();
    if (r.HasError()) continue;
    single = r.Get();
    compound.AddShape(Vec3::sZero(), Quat::sIdentity(), single);
    used++;
  }
  if (used <= 1) return single;
  return compound.Create().Get();
}

RefConst<Shape> box(double hx, double hy, double hz) {
  float r = float(std::min({hx, hy, hz}) * IN * 0.5);
  return BoxShapeSettings(Vec3(float(hx * IN), float(hy * IN), float(hz * IN)), std::min(r, 0.001f)).Create().Get();
}

// ============================================================================
// BODIES
// ============================================================================
int addThing(const std::string& name, Kind kind, RefConst<Shape> shape, double x, double y, double z, Quat rot,
             bool dynamic, double mass_kg, double friction, std::vector<Part> parts, ObjectLayer layer = L_OBJECT) {
  if (dynamic && (kind == K_PIN || kind == K_CUP)) {
    // No two pieces quite the same
    const RealismModel& r = w->options.realism;
    mass_kg *= 1 + w->piece_rng.gauss(r.error(r.piece_mass), 0.5);
    friction *= 1 + w->piece_rng.gauss(r.error(r.piece_friction), 0.5);
  }
  BodyCreationSettings s(shape, at(x, y, z), rot, dynamic ? EMotionType::Dynamic : EMotionType::Static,
                         dynamic ? layer : (layer == L_OBJECT ? ObjectLayer(L_STATIC) : layer));
  s.mFriction = float(friction);
  s.mRestitution = 0.05f;
  if (dynamic) {
    s.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    s.mMassPropertiesOverride.mMass = float(mass_kg);
    s.mMotionQuality = EMotionQuality::LinearCast;
    s.mLinearDamping = 0.05f;
    s.mAngularDamping = 0.1f;
    // Faster than anything on the field really goes (a knocked piece, the robot at full speed and turning): a body the
    // solver kicks harder than this is clipped back (Jolt's own limits are 500 m/s, 47 rad/s)
    bool piece = kind == K_PIN || kind == K_CUP;
    s.mMaxLinearVelocity = piece ? 5.0f : 3.0f;
    s.mMaxAngularVelocity = piece ? 60.0f : kind == K_WHEEL ? 400.0f : 15.0f;  // Wheels spin (a 2 in one at 6 ft/s: 72 rad/s)
  }
  BodyID id = w->physics.GetBodyInterface().CreateAndAddBody(s, dynamic ? EActivation::Activate : EActivation::DontActivate);
  Thing t;
  t.id = id;
  t.name = name;
  t.kind = kind;
  t.is_static = !dynamic;
  t.parts = std::move(parts);
  t.pose0[0] = x; t.pose0[1] = y; t.pose0[2] = z;
  t.pose0[3] = rot.GetX(); t.pose0[4] = rot.GetY(); t.pose0[5] = rot.GetZ(); t.pose0[6] = rot.GetW();
  w->things.push_back(t);
  int index = (int)w->things.size() - 1;
  w->by_body[id.GetIndexAndSequenceNumber()] = index;
  return index;
}

const char* RED = "#d62f2f";
const char* BLUE = "#2a6fd6";
const char* YELLOW = "#f2c41c";

int addPin(double x, double y, double z, Quat rot, const char* lower, const char* upper) {
  char name[32];
  std::snprintf(name, sizeof(name), "pin %d", ++w->counts[0]);
  if (w->cad_field) {
    // (x, y, z) is where the pin's bottom goes, rot turns its axis from straight up
    Quat r = rot * Quat::sFromTo(w->pin_axis, Vec3::sAxisZ());
    Vec3 origin = Vec3(float(x), float(y), float(z)) - r * w->pin_bottom;
    return addThing(name, K_PIN, w->pin_shape, origin.GetX(), origin.GetY(), origin.GetZ(), r, true, PIN_MASS_KG, 0.6,
                    {{w->pin_meshes[0], lower, 1}, {w->pin_meshes[1], upper, 1}});
  }
  return addThing(name, K_PIN, w->pin_shape, x, y, z, rot, true, PIN_MASS_KG, 0.6,
                  {{"pin_lower", lower, 1}, {"pin_upper", upper, 1}});
}

// A cup centered on (x, y, z)
int addCup(double x, double y, double z, Quat rot) {
  char name[32];
  std::snprintf(name, sizeof(name), "cup %d", ++w->counts[1]);
  std::vector<Part> parts = w->cup_parts;
  if (parts.empty()) parts = {{"cup_lower", "#e8eef2", 0.45}, {"cup_upper", "#2b2f36", 1}};
  return addThing(name, K_CUP, w->cup_shape, x, y, z, rot, true, CUP_MASS_KG, 0.5, parts);
}

// A weld between a light piece (a 50 g pin or cup) and something much heavier (the claw, a goal) at the solver's
// default steps is soft: a hard turn bent a gripped combo 13 deg in the jaws, and it stayed bent.  These iterate more
const unsigned WELD_VELOCITY_STEPS = 40, WELD_POSITION_STEPS = 20;

// Welds a and b together for good (a combo, a stack); they stop pushing on each other
void join(int a, int b) {
  FixedConstraintSettings s;
  s.mAutoDetectPoint = true;
  s.mSpace = EConstraintSpace::WorldSpace;
  s.mNumVelocityStepsOverride = WELD_VELOCITY_STEPS;
  s.mNumPositionStepsOverride = WELD_POSITION_STEPS;
  Ref<Constraint> c = w->physics.GetBodyInterface().CreateConstraint(&s, w->things[a].id, w->things[b].id);
  w->physics.AddConstraint(c);
  w->welds.push_back(c);
  w->joined.insert({std::min(a, b), std::max(a, b)});
}

// The official drawing's coordinates, centered on the field (audience view) -> the code's field frame
void fromCentered(double cx, double cy, double& x, double& y) {
  double t = -w->options.field_turn_deg * PI / 180;  // Turning the frame by +turn turns points by -turn
  x = cx * std::cos(t) - cy * std::sin(t);
  y = cx * std::sin(t) + cy * std::cos(t);
}
// The drawing's coordinates as printed (inches from the bottom-left corner) -> the code's field frame
void fromDrawing(double X, double Y, double& x, double& y) { fromCentered(X - 70.2, Y - 70.2, x, y); }
double headingFromDrawing(double drawing_heading_deg) { return (drawing_heading_deg + w->options.field_turn_deg) * PI / 180; }

// A shell's wall (a cup), as convex chunks: the mesh's points sorted into sectors around its long axis and bands
// along it, one hull per cell - so things can go inside it
RefConst<Shape> shellShape(const std::vector<const Mesh*>& parts) {
  std::vector<Vec3> points;
  for (const Mesh* m : parts)
    for (size_t i = 0; i + 2 < m->positions.size(); i += 3) points.push_back(Vec3(m->positions[i], m->positions[i + 1], m->positions[i + 2]));
  Vec3 lo = points[0], hi = points[0];
  for (Vec3 p : points) { lo = Vec3::sMin(lo, p); hi = Vec3::sMax(hi, p); }
  int axis = 0;
  Vec3 size = hi - lo;
  for (int k = 1; k < 3; k++) if (size[k] > size[axis]) axis = k;
  Vec3 center = (lo + hi) * 0.5f;
  const int sectors = 16, bands = 8;
  std::vector<std::vector<Vec3>> cells(sectors * bands);
  int u = (axis + 1) % 3, v = (axis + 2) % 3;
  for (Vec3 p : points) {
    double a = std::atan2(p[v] - center[v], p[u] - center[u]) + PI;
    int s = std::min(sectors - 1, int(a / (2 * PI) * sectors));
    int b = std::min(bands - 1, int((p[axis] - lo[axis]) / size[axis] * bands));
    cells[b * sectors + s].push_back(p * float(IN));
  }
  StaticCompoundShapeSettings compound;
  for (auto& cell : cells) {
    if (cell.size() < 8) continue;
    ConvexHullShapeSettings settings(cell.data(), (int)cell.size(), 0.0005f);
    ShapeSettings::ShapeResult result = settings.Create();
    if (!result.HasError()) compound.AddShape(Vec3::sZero(), Quat::sIdentity(), result.Get());
  }
  return compound.Create().Get();
}

RefConst<Shape> hullOf(const Mesh& m) {
  std::vector<Vec3> points;
  for (size_t i = 0; i + 2 < m.positions.size(); i += 3)
    points.push_back(Vec3(float(m.positions[i] * IN), float(m.positions[i + 1] * IN), float(m.positions[i + 2] * IN)));
  return hull(points);
}

// ============================================================================
// TOGGLES
// ============================================================================
// A toggle (game manual v2.2: glossary "Toggle", SC4; Appendix A "Toggle Specifications", "Toggle Assembly - Starting
// Orientation"; the field CAD's 276-9250-120): a rounded triangle 25.8 in long, faces 2.05 in wide, on an axle through
// its middle - 1.19 in from its corners, 0.84 in from its faces - held over the wall by a bracket at each end. One face
// lies flat on the brackets' ramps, sloped 30 degrees down out of the field: seated (SC4a), the face up and into the
// field the color it shows. Its axle rides in a slot up each bracket, so it turns only by rolling over a corner, its
// axle lifted 0.35 in: three seated places 120 degrees apart, its weight holding it in each. Each starts yellow up and
// into the field, its side's alliance color facing out of it. Which quadrant's yellow pin halves it owns (SC5): the one
// at its wall - in the code's field frame red at the east and south walls, blue at the north and west
const double TOGGLE_MASS_KG = 0.37;    // ESTIMATE: the CAD's extrusion (316 cm3) and end caps (2 x 17) at ABS's 1.05 g/cm3
// Its axle's hubs sit in the bottom of a slot up each bracket: they can rise 0.48 in, the slot leaning 12 degrees out
// of the field (the CAD's brackets)
const double TOGGLE_SLOT_IN = 0.48, TOGGLE_SLOT_LEAN_DEG = 12;
// ESTIMATE: friction of its plastic (Jolt takes the geometric mean of two bodies': on the robot's parts, 0.35). Its hubs
// turn free on the axle and its corners slide free on the brackets' ramps (the user's choice): turned past its corner it
// always falls onto the next face. Its axle can't move across the slot, so rolling over a corner its corner slides down
// the ramp; plastic on steel (0.27), or 0.003 N m of drag at its hubs, held it part way over, up to 15 degrees past
const double TOGGLE_FRICTION = 0.3, TOGGLE_BRACKET_FRICTION = 0;
const double TOGGLE_SEATED_DEG = 3, TOGGLE_SEATED_IN = 0.03, TOGGLE_STILL_RAD_S = 0.5;  // Seated, at rest: this close
const char* TOGGLE_CAP = "#25282e";    // Its end caps and axle heads (the manual's pictures: black)

// One of the CAD's toggles: its brackets stay put (drawn, and a ramp under each that a face sits on); the triangle - its
// extrusion, each face its color, its end caps and axle heads - is a body of its own, origin on its axle. replaced:
// the CAD meshes it draws differently, for loadCadField to drop
void addToggle(const std::string& name, const std::vector<Part>& parts, double x, double y, double z, Quat rot,
               std::set<std::string>& replaced) {
  struct Piece { const Part* part; const Mesh* mesh; Vec3 lo, hi; };
  std::vector<Piece> brackets, turning;
  for (const Part& part : parts) {
    const Mesh& m = w->meshes[part.mesh];
    Piece p{&part, &m, Vec3::sReplicate(1e9f), Vec3::sReplicate(-1e9f)};
    double bottom = 1e9;
    for (size_t i = 0; i + 2 < m.positions.size(); i += 3) {
      Vec3 v(m.positions[i], m.positions[i + 1], m.positions[i + 2]);
      p.lo = Vec3::sMin(p.lo, v);
      p.hi = Vec3::sMax(p.hi, v);
      bottom = std::min(bottom, z + (rot * v).GetZ());
    }
    (bottom < WALL_H ? brackets : turning).push_back(p);  // The brackets reach down onto the wall
  }
  // The extrusion: the longest piece, along its length. The axle heads: the thinnest along it, centered on the axle
  auto extent = [](const Piece& p, int k) { return p.hi[k] - p.lo[k]; };
  const Piece* prism = &turning[0];
  for (const Piece& p : turning) if ((p.hi - p.lo).ReduceMax() > (prism->hi - prism->lo).ReduceMax()) prism = &p;
  Vec3 size = prism->hi - prism->lo;
  int L = size.GetX() >= size.GetY() && size.GetX() >= size.GetZ() ? 0 : (size.GetY() >= size.GetZ() ? 1 : 2);
  const Piece* head = &turning[0];
  for (const Piece& p : turning) if (extent(p, L) < extent(*head, L)) head = &p;
  Vec3 axle = (head->lo + head->hi) * 0.5f, along = Vec3::sZero();
  axle.SetComponent(L, (prism->lo[L] + prism->hi[L]) * 0.5f);
  along.SetComponent(L, 1);
  // Its faces: out of the field (its side's color), up and into it (yellow), down and into it (on the ramps)
  Vec3 out = rot.Conjugated() * Vec3(float(x), float(y), 0).Normalized();
  out = (out - along * out.Dot(along)).Normalized();
  ToggleInfo t;
  bool red_side = name.find("Red") != std::string::npos;
  Vec3 turned[2] = {Quat::sRotation(along, float(2 * PI / 3)) * out, Quat::sRotation(along, float(-2 * PI / 3)) * out};
  bool first_up = (rot * turned[0]).GetZ() > 0;
  t.faces[0] = first_up ? turned[0] : turned[1];
  t.faces[1] = out;
  t.faces[2] = first_up ? turned[1] : turned[0];
  t.colors[0] = YELLOW;
  t.colors[1] = red_side ? RED : BLUE;
  t.colors[2] = red_side ? BLUE : RED;
  t.shown = t.faces[0];
  t.axle = axle;
  t.along = along;
  float inradius = 0;
  for (size_t i = 0; i + 2 < prism->mesh->positions.size(); i += 3) {
    Vec3 v(prism->mesh->positions[i], prism->mesh->positions[i + 1], prism->mesh->positions[i + 2]);
    inradius = std::max(inradius, (v - axle).Dot(out));
  }

  // The turning pieces' drawings, from the axle (made once for each of the CAD's toggles: two of each side). The
  // extrusion's triangles each go to the face they're nearest (its rounded corners split between two), or the ends.
  // The CAD lists each end cap and axle head twice but has one mesh, at one end: the other end's is it turned half way
  // round its middle line through the axle
  std::vector<Part> drawn;
  auto shifted = [&](const Mesh& m, const std::string& mesh_name, std::function<int(const Vec3&)> pick, int groups) {
    std::vector<Mesh*> out_meshes;
    for (int g = 0; g < groups; g++) out_meshes.push_back(&w->meshes[mesh_name + (groups > 1 ? ":" + std::to_string(g) : "")]);
    if (!out_meshes[0]->positions.empty()) return;  // Made for the other toggle like it
    for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
      Vec3 c[3];
      for (int k = 0; k < 3; k++) c[k] = Vec3(m.positions[m.indices[i + k] * 3], m.positions[m.indices[i + k] * 3 + 1], m.positions[m.indices[i + k] * 3 + 2]);
      Vec3 n = (c[1] - c[0]).Cross(c[2] - c[0]);
      Mesh& o = *out_meshes[pick(n.IsNearZero() ? Vec3::sZero() : n.Normalized())];
      uint32_t base = (uint32_t)o.positions.size() / 3;
      for (int k = 0; k < 3; k++) {
        Vec3 v = c[k] - axle;
        o.positions.insert(o.positions.end(), {v.GetX(), v.GetY(), v.GetZ()});
        o.indices.push_back(base + k);
      }
    }
  };
  std::string base = "toggle " + std::string(red_side ? "red" : "blue") + " side";
  shifted(*prism->mesh, base + " faces", [&](const Vec3& n) {
    if (std::fabs(n.Dot(along)) > 0.7f) return 3;
    int best = 0;
    for (int f = 1; f < 3; f++) if (n.Dot(t.faces[f]) > n.Dot(t.faces[best])) best = f;
    return best;
  }, 4);
  for (int f = 0; f < 4; f++) drawn.push_back({base + " faces:" + std::to_string(f), f < 3 ? t.colors[f] : TOGGLE_CAP, 1});
  replaced.insert(prism->part->mesh);
  Quat other_end = Quat::sRotation(out, float(PI));
  std::set<std::string> seen;
  for (const Piece& p : turning) {
    if (&p == prism) continue;
    std::string mesh_name = base + " " + (&p == head || p.part->mesh == head->part->mesh ? "axle head" : "end cap");
    shifted(*p.mesh, mesh_name, [](const Vec3&) { return 0; }, 1);
    Part part{mesh_name, TOGGLE_CAP, 1};
    if (!seen.insert(p.part->mesh).second) {
      part.quat[0] = other_end.GetX(); part.quat[1] = other_end.GetY(); part.quat[2] = other_end.GetZ(); part.quat[3] = other_end.GetW();
    }
    drawn.push_back(part);
    replaced.insert(p.part->mesh);
  }

  // The brackets, each with a ramp the face down and into the field sits on: where its sheet's top is in that face's
  // plane under the extrusion
  StaticCompoundShapeSettings ramps;
  Vec3 down = t.faces[2], across = down.Cross(along).Normalized();
  Quat ramp_turn = Mat44(Vec4(along, 0), Vec4(across, 0), Vec4(down, 0), Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
  const float RAMP_HALF = 0.05f;
  std::vector<Part> bracket_parts;
  for (const Piece& b : brackets) {
    bracket_parts.push_back(*b.part);
    Vec3 lo = Vec3::sReplicate(1e9f), hi = Vec3::sReplicate(-1e9f);  // (along, across) of its ramp's top
    for (size_t i = 0; i + 2 < b.mesh->positions.size(); i += 3) {
      Vec3 v = Vec3(b.mesh->positions[i], b.mesh->positions[i + 1], b.mesh->positions[i + 2]) - axle;
      if (std::fabs(v.Dot(down) - inradius) > 0.06f || v[L] + axle[L] < prism->lo[L] || v[L] + axle[L] > prism->hi[L]) continue;
      Vec3 p(v.Dot(along), v.Dot(across), 0);
      lo = Vec3::sMin(lo, p);
      hi = Vec3::sMax(hi, p);
    }
    if (hi.GetX() <= lo.GetX()) continue;
    Vec3 c = axle + down * (inradius + RAMP_HALF) + along * (lo.GetX() + hi.GetX()) / 2 + across * (lo.GetY() + hi.GetY()) / 2;
    ramps.AddShape(c * float(IN), ramp_turn, box((hi.GetX() - lo.GetX()) / 2, (hi.GetY() - lo.GetY()) / 2, RAMP_HALF));
  }
  std::string wall = std::fabs(x) > std::fabs(y) ? (x > 0 ? "east" : "west") : (y > 0 ? "north" : "south");
  t.wall = wall;
  t.mount = addThing("toggle " + wall + " brackets", K_TOGGLE, ramps.Create().Get(), x, y, z, rot, false, 0,
                     TOGGLE_BRACKET_FRICTION, bracket_parts);
  t.mount0 = w->physics.GetBodyInterface().GetPosition(w->things[t.mount].id);
  // Its shape: the extrusion's faces, and a round cylinder at each corner (the CAD's corners: round, 0.5 in radius).
  // The CAD's mesh cuts each corner into 5 degree flats: resting on one of them, it stayed part way over its corner
  float corner = 0;
  for (size_t i = 0; i + 2 < prism->mesh->positions.size(); i += 3) {
    Vec3 v = Vec3(prism->mesh->positions[i], prism->mesh->positions[i + 1], prism->mesh->positions[i + 2]) - axle;
    corner = std::max(corner, (v - along * v.Dot(along)).Length());
  }
  // A triangle's corners are twice as far from its middle as its faces: rounded by r, (corner - r) * 2 = inradius - r
  float round_r = 2 * inradius - corner, round_at = 2 * (corner - inradius);
  float lo = prism->lo[L] - axle[L], hi = prism->hi[L] - axle[L];
  StaticCompoundShapeSettings rounded;
  Array<Vec3> core;  // Where its faces meet its corners' rounds, at both ends
  for (int f = 0; f < 3; f++) {
    Vec3 middle = -t.faces[f] * round_at;  // The round across from face f
    rounded.AddShape((middle + along * (lo + hi) / 2) * float(IN), Quat::sFromTo(Vec3::sAxisY(), along),
                     new CylinderShape((hi - lo) / 2 * float(IN), round_r * float(IN), 0.0005f));
    for (int g = 0; g < 3; g++)
      if (g != f)
        for (float end : {lo, hi}) core.push_back((middle + t.faces[g] * round_r + along * end) * float(IN));
  }
  rounded.AddShape(Vec3::sZero(), Quat::sIdentity(), ConvexHullShapeSettings(core.data(), (int)core.size(), 0.0005f).Create().Get());
  Vec3 at_axle = Vec3(float(x), float(y), float(z)) + rot * axle;
  t.body = addThing("toggle " + wall, K_TOGGLE, rounded.Create().Get(), at_axle.GetX(), at_axle.GetY(), at_axle.GetZ(), rot,
                    true, TOGGLE_MASS_KG, TOGGLE_FRICTION, drawn);
  {
    // Awake always: held still by a robot long enough it slept, and stayed up on its corner once the robot left
    BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[t.body].id);
    lock.GetBody().SetAllowSleeping(false);
  }
  t.rest = rot;
  w->toggles.push_back(t);
}

// The toggles on their axles, in their brackets' slots - once the brackets are where this event's field has them
// (perturbField moves them with their walls)
void setupToggles() {
  BodyInterface& bi = w->physics.GetBodyInterface();
  for (ToggleInfo& t : w->toggles) {
    RVec3 mount;
    Quat turn;
    bi.GetPositionAndRotation(w->things[t.mount].id, mount, turn);
    RVec3 axle = mount + turn * (t.axle * float(IN));
    bi.SetPosition(w->things[t.body].id, axle, EActivation::DontActivate);
    w->things[t.body].pose0[0] = axle.GetX() / IN;
    w->things[t.body].pose0[1] = axle.GetY() / IN;
    SixDOFConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mPosition1 = s.mPosition2 = axle;
    // Y: up its brackets' slots, leaning out of the field
    Vec3 along = turn * t.along, out = turn * t.faces[1];
    float lean = float(TOGGLE_SLOT_LEAN_DEG * PI / 180);
    s.mAxisX1 = s.mAxisX2 = along;
    s.mAxisY1 = s.mAxisY2 = (Vec3::sAxisZ() * std::cos(lean) + out * std::sin(lean)).Normalized();
    s.MakeFixedAxis(SixDOFConstraintSettings::EAxis::TranslationX);
    s.SetLimitedAxis(SixDOFConstraintSettings::EAxis::TranslationY, 0, float(TOGGLE_SLOT_IN * IN));
    s.MakeFixedAxis(SixDOFConstraintSettings::EAxis::TranslationZ);
    s.MakeFreeAxis(SixDOFConstraintSettings::EAxis::RotationX);
    s.MakeFixedAxis(SixDOFConstraintSettings::EAxis::RotationY);
    s.MakeFixedAxis(SixDOFConstraintSettings::EAxis::RotationZ);
    t.joint = static_cast<SixDOFConstraint*>(bi.CreateConstraint(&s, w->things[t.mount].id, w->things[t.body].id));
    w->physics.AddConstraint(t.joint);
  }
}

// After each step: how each toggle's set (SC4) - seated (a face flat on its ramps, its axle down, at rest) and no robot
// touching it - and an event when it's set to a new color
void updateToggles() {
  BodyInterface& bi = w->physics.GetBodyInterface();
  for (ToggleInfo& t : w->toggles) {
    BodyID id = w->things[t.body].id;
    RVec3 p, mount;
    Quat q, turn;
    bi.GetPositionAndRotation(id, p, q);
    bi.GetPositionAndRotation(w->things[t.mount].id, mount, turn);
    Quat from_rest = q * t.rest.Conjugated();
    double angle = 2 * std::atan2(double(from_rest.GetXYZ().Dot(turn * t.along)), double(from_rest.GetW()));
    double lift = (p - (mount + turn * (t.axle * float(IN)))).GetZ() / IN;
    bool seated = std::fabs(std::remainder(angle, 2 * PI / 3)) < TOGGLE_SEATED_DEG * PI / 180 && lift < TOGGLE_SEATED_IN &&
                  bi.GetAngularVelocity(id).Length() < TOGGLE_STILL_RAD_S;
    Vec3 shown = turn * t.shown;
    int face = 0;
    for (int f = 1; f < 3; f++) if ((q * t.faces[f]).Dot(shown) > (q * t.faces[face]).Dot(shown)) face = f;
    std::string color = t.colors[face] == RED ? "red" : t.colors[face] == BLUE ? "blue" : "yellow";
    t.set = seated && !t.touched ? color : "";
    if (!t.set.empty() && t.set != t.flipped) {
      event(w->now, "toggle " + t.wall + " flipped to " + t.set);
      t.flipped = t.set;
    }
  }
}

// The official field (field-override.bin, from import-field.py): goals, loaders, toggles, pins and cups
bool loadCadField(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  auto u32 = [&]() { uint32_t v = 0; in.read((char*)&v, 4); return v; };
  auto str = [&]() { uint16_t n = 0; in.read((char*)&n, 2); std::string s(n, '\0'); in.read(&s[0], n); return s; };
  char magic[8];
  in.read(magic, 8);
  if (std::string(magic, 8) != "RWFIELD1") return false;
  std::vector<std::string> mesh_names;
  for (uint32_t m = u32(); m > 0; m--) {
    std::string name = str();
    Mesh& mesh = w->meshes[name];
    mesh.positions.resize(u32() * 3);
    in.read((char*)mesh.positions.data(), mesh.positions.size() * 4);
    mesh.indices.resize(u32() * 3);
    in.read((char*)mesh.indices.data(), mesh.indices.size() * 4);
    mesh_names.push_back(name);
  }
  w->cad_field = true;
  double t = -w->options.field_turn_deg * PI / 180;
  Quat turn = Quat::sRotation(Vec3::sAxisZ(), float(t));
  std::map<std::string, RefConst<Shape>> shapes;  // By kind + meshes
  std::set<std::string> replaced;                 // CAD meshes drawn some other way (the toggles')
  int goal_count = 0;
  for (uint32_t b = u32(); b > 0; b--) {
    std::string name = str(), kind = str();
    float pose[7];
    in.read((char*)pose, sizeof(pose));
    std::vector<Part> parts;
    std::vector<const Mesh*> meshes;
    std::string key = kind;
    for (uint32_t p = u32(); p > 0; p--) {
      uint32_t mesh = u32();
      std::string color = str();
      float opacity;
      in.read((char*)&opacity, 4);
      // A loader's chute is drawn see-through, so the pin waiting in it shows
      parts.push_back({mesh_names[mesh], color, kind == "loader" ? std::min(opacity, 0.45f) : opacity});
      meshes.push_back(&w->meshes[mesh_names[mesh]]);
      key += ":" + mesh_names[mesh];
    }
    // Match loads wait outside the field in the CAD: each loader gets one from loadPin()
    bool movable = kind == "pin" || kind == "cup";
    if (movable && (std::fabs(pose[0]) > 71 || std::fabs(pose[1]) > 71)) continue;
    if (kind == "toggle") {
      double x, y;
      fromCentered(pose[0], pose[1], x, y);
      addToggle(name, parts, x, y, pose[2], turn * Quat(pose[3], pose[4], pose[5], pose[6]).Normalized(), replaced);
      continue;
    }
    if (!shapes.count(key)) {
      if (kind == "pin") {
        StaticCompoundShapeSettings compound;
        for (const Mesh* m : meshes) compound.AddShape(Vec3::sZero(), Quat::sIdentity(), hullOf(*m));
        shapes[key] = compound.Create().Get();
        if (w->pin_meshes.empty()) {
          for (auto& part : parts) w->pin_meshes.push_back(part.mesh);
          // Its long axis and bottom, from its points
          Vec3 lo(1e9f, 1e9f, 1e9f), hi(-1e9f, -1e9f, -1e9f);
          for (const Mesh* m : meshes)
            for (size_t i = 0; i + 2 < m->positions.size(); i += 3) {
              Vec3 p(m->positions[i], m->positions[i + 1], m->positions[i + 2]);
              lo = Vec3::sMin(lo, p);
              hi = Vec3::sMax(hi, p);
            }
          Vec3 size = hi - lo;
          int axis = size.GetX() >= size.GetY() && size.GetX() >= size.GetZ() ? 0 : (size.GetY() >= size.GetZ() ? 1 : 2);
          w->pin_axis = Vec3::sZero();
          w->pin_axis.SetComponent(axis, 1);
          w->pin_bottom = (lo + hi) * 0.5f;
          w->pin_bottom.SetComponent(axis, lo[axis]);
          w->pin_length = size[axis];
        }
        w->pin_shape = shapes[key];
      } else if (kind == "cup") {
        shapes[key] = shellShape(meshes);
      } else {
        Mesh all;
        // A loader is always open: its field side, up to where the chute rises over the wall, doesn't collide - the
        // claw reaches the pin inside
        Vec3 open = Vec3::sZero();
        if (kind == "loader") open = (Quat(pose[3], pose[4], pose[5], pose[6]).Normalized().Conjugated() * Vec3(-pose[0], -pose[1], 0)).Normalized();
        for (const Mesh* m : meshes) {
          uint32_t base = (uint32_t)all.positions.size() / 3;
          all.positions.insert(all.positions.end(), m->positions.begin(), m->positions.end());
          for (size_t i = 0; i + 2 < m->indices.size(); i += 3) {
            Vec3 c = Vec3::sZero();
            for (int k = 0; k < 3; k++) c += Vec3(m->positions[m->indices[i + k] * 3], m->positions[m->indices[i + k] * 3 + 1], m->positions[m->indices[i + k] * 3 + 2]);
            c /= 3.0f;
            if (kind == "loader" && Vec3(c.GetX(), c.GetY(), 0).Dot(open) > 0.6f && c.GetZ() > 0.2f && c.GetZ() < 12.0f) continue;
            for (int k = 0; k < 3; k++) all.indices.push_back(base + m->indices[i + k]);
          }
        }
        shapes[key] = meshShape(all);
      }
    }
    // The robot's solid stand-in: a hull around the piece. A loader's is what's behind its pin (the pin stands over
    // its origin, 1.6 in around) and its top above the opening, so the claw reaches all the way around the pin
    RefConst<Shape> solid;
    if (!movable) {
      Vec3 open = Vec3::sZero();
      if (kind == "loader") open = (Quat(pose[3], pose[4], pose[5], pose[6]).Normalized().Conjugated() * Vec3(-pose[0], -pose[1], 0)).Normalized();
      std::vector<std::vector<Vec3>> groups(2);
      for (const Mesh* m : meshes)
        for (size_t i = 0; i + 2 < m->positions.size(); i += 3) {
          Vec3 p(m->positions[i], m->positions[i + 1], m->positions[i + 2]);
          if (kind != "loader") groups[0].push_back(p);
          else {
            if (Vec3(p.GetX(), p.GetY(), 0).Dot(open) <= -1.7f) groups[0].push_back(p);
            if (p.GetZ() >= 12.0f) groups[1].push_back(p);
          }
        }
      solid = hullOf(groups);
    }
    double x, y;
    fromCentered(pose[0], pose[1], x, y);
    Quat rot = turn * Quat(pose[3], pose[4], pose[5], pose[6]).Normalized();
    Kind k = kind == "goal" ? K_GOAL : kind == "loader" ? K_LOADER : kind == "toggle" ? K_TOGGLE : kind == "pin" ? K_PIN : K_CUP;
    std::string label = kind == "goal" ? "goal " + std::to_string(++goal_count) : (kind == "pin" || kind == "cup" ? kind : name);
    if (movable) {
      label += " " + std::to_string(++w->counts[kind == "cup"]);
    }
    addThing(label, k, shapes[key], x, y, pose[2], rot, movable, kind == "pin" ? PIN_MASS_KG : CUP_MASS_KG,
             kind == "pin" ? 0.6 : 0.5, parts, movable ? ObjectLayer(L_OBJECT) : ObjectLayer(L_FINE));
    int piece = (int)w->things.size() - 1;
    if (kind == "cup" && w->cup_parts.empty()) {
      w->cup_parts = parts;
      w->cup_shape = shapes[key];
    }
    if (solid) addThing(label + " (solid)", k, solid, x, y, pose[2], rot, false, 0, 0.5, {}, L_SOLID);
    if (kind == "goal") {
      // Its top: the highest point of its meshes, turned upright with the body
      double top = 0;
      for (const Mesh* m : meshes)
        for (size_t i = 0; i + 2 < m->positions.size(); i += 3) {
          Vec3 p = Quat(pose[3], pose[4], pose[5], pose[6]).Normalized() * Vec3(m->positions[i], m->positions[i + 1], m->positions[i + 2]);
          top = std::max(top, double(p.GetZ()) + pose[2]);
        }
      w->goals.push_back({label, x, y, top, piece, {}});
    }
    if (kind == "loader") {
      // Its chute's bottom is over its origin; it opens away from the wall it's on
      double facing = std::fabs(x) > std::fabs(y) ? (x > 0 ? -PI / 2 : PI / 2) : (y > 0 ? PI : 0);
      Loader l;
      l.x = x;
      l.y = y;
      l.facing = facing;
      l.team = name.find("831") != std::string::npos ? 0 : 1;
      l.body = piece;
      w->loaders.push_back(l);
      shapes.erase(key);  // The next loader cuts its own open side
    }
  }
  for (const std::string& mesh : replaced) w->meshes.erase(mesh);
  return true;
}

// The field as this event set it up (realism.h, MANUAL <T5>): each wall a little in or out, and what's against it
// with it; goals, loaders and toggles off their spots; scoring objects moved and turned in groups (a stack, a cross, a
// combo), what's standing in a goal with the goal
void perturbField() {
  const RealismModel& r = w->options.realism;
  if (!r.on()) return;
  RandomStream rng(w->options.seed, "field");
  BodyInterface& bi = w->physics.GetBodyInterface();
  double half = w->options.field_half_in;
  for (double& shift : w->wall_shift) shift = rng.gauss(r.error(r.wall_in), 1.0);
  // What's within 6 in of a wall moves with it
  auto withWalls = [&](double x, double y, double& dx, double& dy) {
    if (y > half - 6) dy += w->wall_shift[0];
    if (x > half - 6) dx += w->wall_shift[1];
    if (y < -half + 6) dy -= w->wall_shift[2];
    if (x < -half + 6) dx -= w->wall_shift[3];
  };
  auto where = [&](int t) { RVec3 p = bi.GetPosition(w->things[t].id); return Vec{p.GetX() / IN, p.GetY() / IN, p.GetZ() / IN}; };
  // Moves thing t by (dx, dy), turned counterclockwise by turn (radians) about (cx, cy)
  auto move = [&](int t, double dx, double dy, double turn = 0, double cx = 0, double cy = 0) {
    Thing& thing = w->things[t];
    RVec3 p;
    Quat q;
    bi.GetPositionAndRotation(thing.id, p, q);
    double x = p.GetX() / IN - cx, y = p.GetY() / IN - cy, c = std::cos(turn), s = std::sin(turn);
    double nx = cx + x * c - y * s + dx, ny = cy + x * s + y * c + dy;
    Quat nq = (Quat::sRotation(Vec3::sAxisZ(), float(turn)) * q).Normalized();
    bi.SetPositionAndRotation(thing.id, RVec3(float(nx * IN), float(ny * IN), p.GetZ()), nq,
                              thing.is_static ? EActivation::DontActivate : EActivation::Activate);
    thing.pose0[0] = nx;
    thing.pose0[1] = ny;
    if (thing.is_static) { thing.pose0[3] = nq.GetX(); thing.pose0[4] = nq.GetY(); thing.pose0[5] = nq.GetZ(); thing.pose0[6] = nq.GetW(); }
  };
  auto isSolid = [&](int t) {
    const std::string& n = w->things[t].name;
    return n.size() > 8 && n.compare(n.size() - 8, 8, " (solid)") == 0;
  };

  // Field elements. A solid stand-in (made right after its element) moves with it
  struct Anchor { double x, y, dx, dy; };
  std::vector<Anchor> goals;
  int wall = 0;
  double last_dx = 0, last_dy = 0;
  for (int t = 0; t < (int)w->things.size(); t++) {
    Thing& thing = w->things[t];
    if (!thing.is_static || !thing.simulated || thing.kind == K_FLOOR) continue;
    Vec p = where(t);
    double dx = 0, dy = 0;
    if (isSolid(t)) {
      dx = last_dx;
      dy = last_dy;
    } else if (thing.kind == K_WALL) {
      const double out[4][2] = {{0, 1}, {1, 0}, {0, -1}, {-1, 0}};  // buildField's order
      dx = out[wall % 4][0] * w->wall_shift[wall % 4];
      dy = out[wall % 4][1] * w->wall_shift[wall % 4];
      wall++;
    } else if (thing.kind == K_GOAL) {
      dx = rng.gauss(r.error(r.element_in), 1.0);
      dy = rng.gauss(r.error(r.element_in), 1.0);
      goals.push_back({p.x, p.y, dx, dy});
      for (GoalInfo& g : w->goals) if (g.body == t) { g.x += dx; g.y += dy; }
    } else if (thing.kind == K_LOADER) {
      // Along its wall, and with it
      (std::fabs(p.x) > std::fabs(p.y) ? dy : dx) = rng.gauss(r.error(r.element_in), 1.0);
      withWalls(p.x, p.y, dx, dy);
      for (Loader& l : w->loaders) if (l.body == t) { l.x += dx; l.y += dy; }
    } else {
      withWalls(p.x, p.y, dx, dy);  // Toggles, on the walls
    }
    move(t, dx, dy);
    last_dx = dx;
    last_dy = dy;
  }

  // Scoring objects, in groups: pieces within 5 in of each other (a cross's pins are 4.6 in from its middle, a wall
  // stack's cups 3.2 apart)
  std::vector<int> pieces;
  for (int t = 0; t < (int)w->things.size(); t++)
    if (!w->things[t].is_static && (w->things[t].kind == K_PIN || w->things[t].kind == K_CUP)) pieces.push_back(t);
  std::vector<int> group(pieces.size());
  for (size_t i = 0; i < pieces.size(); i++) group[i] = (int)i;
  std::function<int(int)> root = [&](int i) { return group[i] == i ? i : group[i] = root(group[i]); };
  for (size_t i = 0; i < pieces.size(); i++)
    for (size_t j = i + 1; j < pieces.size(); j++) {
      Vec a = where(pieces[i]), b = where(pieces[j]);
      if (std::hypot(a.x - b.x, a.y - b.y) < 5) group[root((int)i)] = root((int)j);
    }
  for (size_t g = 0; g < pieces.size(); g++) {
    if (root((int)g) != (int)g) continue;
    std::vector<int> members;
    double cx = 0, cy = 0;
    for (size_t i = 0; i < pieces.size(); i++)
      if (root((int)i) == (int)g) {
        members.push_back(pieces[i]);
        Vec p = where(pieces[i]);
        cx += p.x;
        cy += p.y;
      }
    cx /= members.size();
    cy /= members.size();
    const Anchor* in_goal = nullptr;
    for (int t : members) {
      Vec p = where(t);
      for (const Anchor& a : goals) if (std::hypot(p.x - a.x, p.y - a.y) < 1.5) in_goal = &a;
    }
    double dx, dy, turn;
    if (in_goal) {
      dx = in_goal->dx;
      dy = in_goal->dy;
      turn = 0;
    } else {
      dx = rng.gauss(r.error(r.object_in), 1.0);
      dy = rng.gauss(r.error(r.object_in), 1.0);
      turn = rng.gauss(r.error(r.object_deg), 15) * PI / 180;
      // Against a wall: not into it, and not turned into it
      bool near_wall = false;
      if (cy > half - 6) { dy = -std::fabs(dy); near_wall = true; }
      if (cx > half - 6) { dx = -std::fabs(dx); near_wall = true; }
      if (cy < -half + 6) { dy = std::fabs(dy); near_wall = true; }
      if (cx < -half + 6) { dx = std::fabs(dx); near_wall = true; }
      if (near_wall) turn = 0;
      withWalls(cx, cy, dx, dy);
    }
    for (int t : members) move(t, dx, dy, turn, cx, cy);
  }
}

void buildField() {
  double half = w->options.field_half_in;
  w->meshes["box_unit"] = Mesh();
  addBoxMesh(w->meshes["box_unit"], 0, 0, 0, 0.5, 0.5, 0.5);
  // Floor and walls (drawn by the viewer from their parts: a unit box scaled through its own mesh)
  {
    Mesh& floor = w->meshes["floor"];
    addBoxMesh(floor, 0, 0, -0.5, half + WALL_T, half + WALL_T, 0.5);
    // 20 in thick, top at z = 0: a robot the lift pushes hard into it gets pushed back up instead of through
    RefConst<Shape> slab = RotatedTranslatedShapeSettings(Vec3(0, 0, float(-9.5 * IN)), Quat::sIdentity(),
                                                          box(half + WALL_T + 10, half + WALL_T + 10, 10)).Create().Get();
    addThing("floor", K_FLOOR, slab, 0, 0, -0.5, Quat::sIdentity(), false, 0, 0.8, {{"floor", "#9aa0a6", 1}});
  }
  {
    Mesh& wall = w->meshes["wall"];
    addBoxMesh(wall, 0, 0, WALL_H / 2, half + WALL_T, WALL_T / 2, WALL_H / 2);
    for (int i = 0; i < 4; i++) {
      double h = i * PI / 2;
      double x = std::sin(h) * (half + WALL_T / 2), y = std::cos(h) * (half + WALL_T / 2);
      // As tall as the real one, and 6 in on under the floor: what's over its top (the robot's claw out on its arm) passes
      // over it
      RefConst<Shape> panel = RotatedTranslatedShapeSettings(Vec3(0, 0, float(-3 * IN)), Quat::sIdentity(),
                                                             box(half + WALL_T, WALL_T / 2, WALL_H / 2 + 3)).Create().Get();
      addThing("wall", K_WALL, panel, x, y, WALL_H / 2, headingQuat(h), false, 0, 0.4, {{"wall", "#c9ced6", 0.35}});
      w->things.back().pose0[2] = 0;
    }
    // The wall bodies' shape is centered; their drawing mesh starts at the floor
  }
  if (!w->options.game_objects) {
    perturbField();
    return;
  }
  if (loadCadField(w->options.field_file)) {
    perturbField();
    setupLoaders();
    setupToggles();
    return;
  }

  // Goals: drawing positions; red / blue alliance goals and the neutral and center ones
  struct GoalSpec { double X, Y; const char* color; double base; };
  const GoalSpec goals[] = {{46.66, 117.30, "#25282e", 2.52}, {93.75, 117.30, BLUE, 0},   {23.11, 93.75, "#25282e", 2.52},
                            {117.30, 93.75, BLUE, 0},          {70.20, 70.20, "#25282e", 5.52}, {23.11, 46.66, RED, 0},
                            {117.30, 46.66, "#25282e", 2.52},  {46.66, 23.11, RED, 0},   {93.75, 23.11, "#25282e", 2.52}};
  std::map<double, RefConst<Shape>> goal_shapes;
  int goal_number = 0;
  for (auto& g : goals) {
    char mesh_name[32];
    std::snprintf(mesh_name, sizeof(mesh_name), "goal_%.2f", g.base);
    if (!w->meshes.count(mesh_name)) w->meshes[mesh_name] = goalMesh(g.base);
    if (!goal_shapes.count(g.base)) goal_shapes[g.base] = meshShape(w->meshes[mesh_name]);
    double x, y;
    fromDrawing(g.X, g.Y, x, y);
    char name[32];
    std::snprintf(name, sizeof(name), "goal %d", ++goal_number);
    int goal_body = addThing(name, K_GOAL, goal_shapes[g.base], x, y, 0, Quat::sIdentity(), false, 0, 0.5, {{mesh_name, g.color, 1}}, L_FINE);
    std::vector<std::vector<Vec3>> hull(1);
    const Mesh& gm = w->meshes[mesh_name];
    for (size_t i = 0; i + 2 < gm.positions.size(); i += 3) hull[0].push_back(Vec3(gm.positions[i], gm.positions[i + 1], gm.positions[i + 2]));
    addThing(std::string(name) + " (solid)", K_GOAL, hullOf(hull), x, y, 0, Quat::sIdentity(), false, 0, 0.5, {}, L_SOLID);
    w->goals.push_back({name, x, y, g.base + GOAL_TAPER, goal_body, {}});
  }

  // Loaders: in the corners, against the left and right walls of the drawing, opening toward the field
  {
    Mesh& m = w->meshes["loader"];
    double hw = LOADER_W / 2, hd = LOADER_D / 2, wall = (LOADER_W - LOADER_IN) / 2;
    // In the loader's frame: y = into the field (the opening), x = along the wall
    addBoxMesh(m, 0, -hd + wall / 2, LOADER_H / 2, hw, wall / 2, LOADER_H / 2);                 // Back
    addBoxMesh(m, -hw + wall / 2, 0, LOADER_H / 2, wall / 2, hd, LOADER_H / 2);                 // Sides
    addBoxMesh(m, hw - wall / 2, 0, LOADER_H / 2, wall / 2, hd, LOADER_H / 2);
    addBoxMesh(m, 0, hd - wall / 2, (LOADER_H + LOADER_OPENING) / 2, hw, wall / 2, (LOADER_H - LOADER_OPENING) / 2);  // Front, above the opening
    addBoxMesh(m, 0, 0, 0.075, hw, hd, 0.075);                                                  // Floor
    StaticCompoundShapeSettings compound;
    compound.AddShape(Vec3(0, float((-hd + wall / 2) * IN), float(LOADER_H / 2 * IN)), Quat::sIdentity(), box(hw, wall / 2, LOADER_H / 2));
    compound.AddShape(Vec3(float((-hw + wall / 2) * IN), 0, float(LOADER_H / 2 * IN)), Quat::sIdentity(), box(wall / 2, hd, LOADER_H / 2));
    compound.AddShape(Vec3(float((hw - wall / 2) * IN), 0, float(LOADER_H / 2 * IN)), Quat::sIdentity(), box(wall / 2, hd, LOADER_H / 2));
    compound.AddShape(Vec3(0, float((hd - wall / 2) * IN), float((LOADER_H + LOADER_OPENING) / 2 * IN)), Quat::sIdentity(),
                      box(hw, wall / 2, (LOADER_H - LOADER_OPENING) / 2));
    compound.AddShape(Vec3(0, 0, float(0.075 * IN)), Quat::sIdentity(), box(hw, hd, 0.075));
    RefConst<Shape> shape = compound.Create().Get();
    const double spots[4][3] = {{3.74, 11.44, 90}, {3.74, 128.97, 90}, {136.67, 11.44, 270}, {136.67, 128.97, 270}};
    for (int i = 0; i < 4; i++) {
      double x, y;
      fromDrawing(spots[i][0], spots[i][1], x, y);
      double facing = headingFromDrawing(spots[i][2]);
      addThing(i < 2 ? "red loader" : "blue loader", K_LOADER, shape, x, y, 0, headingQuat(facing), false, 0, 0.3,
               {{"loader", i < 2 ? RED : BLUE, 0.55}});
      Loader l;
      l.x = x;
      l.y = y;
      l.facing = facing;
      l.team = i < 2 ? 0 : 1;
      l.body = (int)w->things.size() - 1;
      w->loaders.push_back(l);
    }
  }

  // Toggles on top of the walls, at the middle of each
  {
    Mesh& m = w->meshes["toggle"];
    addBoxMesh(m, 0, 0, WALL_H + 0.85, 13, 1.0, 0.85);
    for (int i = 0; i < 4; i++) {
      double h = i * PI / 2;
      double x = std::sin(h) * (half + 0.5), y = std::cos(h) * (half + 0.5);
      addThing("toggle", K_TOGGLE, box(13, 1.0, 0.85), x, y, WALL_H + 0.85, headingQuat(h), false, 0, 0.5, {{"toggle", YELLOW, 1}});
      w->things.back().pose0[2] = 0;
    }
  }

  // Scoring objects (head-to-head layout, game manual "Scoring Object Locations")
  w->pin_shape = makePinShape();
  w->cup_shape = makeCupShape();
  Mesh& pl = w->meshes["pin_lower"];
  addRevolved(pl, pinProfile(true), 16, true, false);
  Mesh& pu = w->meshes["pin_upper"];
  addRevolved(pu, pinProfile(false), 16, false, true);
  Mesh& cl = w->meshes["cup_lower"];
  addRevolved(cl, {{CUP_END_R, 0}, {CUP_WAIST_R, CUP_WAIST_Z}}, 16, false, false);
  Mesh& cu = w->meshes["cup_upper"];
  addRevolved(cu, {{CUP_WAIST_R, CUP_WAIST_Z}, {CUP_END_R, CUP_H}}, 16, false, false);
  auto standingPin = [&](double X, double Y, const char* lower, const char* upper, double z = 0) {
    double x, y;
    fromDrawing(X, Y, x, y);
    addPin(x, y, z, Quat::sIdentity(), lower, upper);
  };
  // Along each wall: two groups of cup, cup with a yellow pin in it, cup
  for (double along : {46.66, 93.75}) {
    for (int wall = 0; wall < 4; wall++) {
      for (int k = -1; k <= 1; k++) {
        double a = along + k * 3.16;
        double X = wall == 0 ? a : (wall == 1 ? a : (wall == 2 ? 1.58 : 138.83));
        double Y = wall == 0 ? 1.58 : (wall == 1 ? 138.83 : a);
        double x, y;
        fromDrawing(X, Y, x, y);
        addCup(x, y, 0, Quat::sIdentity());
        if (k == 0) addPin(x, y, 4.0, Quat::sIdentity(), YELLOW, YELLOW);  // Resting on the cup's rim, bottom inside
      }
    }
  }
  // Yellow pins standing in the neutral and center goals
  for (auto& g : goals)
    if (std::string(g.color) == "#25282e") standingPin(g.X, g.Y, YELLOW, YELLOW, g.base + GOAL_TAPER - 0.4);
  // Pins standing on their own
  standingPin(117.30, 117.30, YELLOW, YELLOW);
  standingPin(93.75, 93.75, YELLOW, YELLOW);
  standingPin(46.66, 46.66, YELLOW, YELLOW);
  standingPin(23.11, 23.11, YELLOW, YELLOW);
  standingPin(49.82, 70.20, RED, YELLOW);
  standingPin(70.20, 49.82, RED, YELLOW);
  standingPin(90.59, 70.20, BLUE, YELLOW);
  standingPin(70.20, 90.59, BLUE, YELLOW);
  // Crosses: four pins lying, tips out
  const double crosses[4][2] = {{23.11, 117.30}, {46.66, 93.75}, {93.75, 46.66}, {117.30, 23.11}};
  const char* cross_colors[4][2] = {{RED, YELLOW}, {BLUE, YELLOW}, {RED, BLUE}, {YELLOW, YELLOW}};
  for (auto& c : crosses) {
    double cx, cy;
    fromDrawing(c[0], c[1], cx, cy);
    for (int k = 0; k < 4; k++) {
      double h = k * PI / 2;  // Tip direction
      // Lying on its side: the pin's +z (tip) points along heading h, its collar resting on the floor
      Quat lay = headingQuat(h) * Quat::sRotation(Vec3::sAxisX(), float(-PI / 2));
      double reach = 2.0;  // Bottoms clear of each other
      addPin(cx + std::sin(h) * reach, cy + std::cos(h) * reach, PIN_COLLAR_R, lay, cross_colors[k][0], cross_colors[k][1]);
    }
  }
  perturbField();
  setupLoaders();
}

// A match load standing in the loader's chute, held there: a cup with a pin nested in its top, the way the drive team
// drops them in - or a bare pin standing on the chute's floor, where the body model's loads.east/west say so.  false
// when the match loads have run out
bool loadPin(Loader& l) {
  if (l.team != 0 || w->match_loads <= 0) return false;  // Skills: through the red loaders
  if (l.x > 0 ? w->body.no_loads_east : w->body.no_loads_west) return false;
  w->match_loads--;
  const std::vector<bool>& plan = l.x > 0 ? w->body.loads_east : w->body.loads_west;
  bool bare = l.loaded < (int)plan.size() && plan[l.loaded];
  l.loaded++;
  // Where in the chute it stands (0.1 in of room around a pin's collar or a cup's rim)
  const RealismModel& r = w->options.realism;
  double x = l.x + w->load_rng.gauss(r.error(r.load_in), 0.1), y = l.y + w->load_rng.gauss(r.error(r.load_in), 0.1);
  if (bare) {
    l.ready = addPin(x, y, l.spot_z + 0.02, Quat::sIdentity(), RED, YELLOW);
  } else {
    double cup_z = l.spot_z + CUP_HALF + 0.02;
    int cup = addCup(x, y, cup_z, Quat::sIdentity());
    l.ready = addPin(x, y, cup_z + PIN_OVER_CUP - w->pin_length / 2, Quat::sIdentity(), RED, YELLOW);
    w->nested[l.ready] = cup;
    join(l.ready, cup);
  }
  FixedConstraintSettings s;
  s.mAutoDetectPoint = true;
  s.mSpace = EConstraintSpace::WorldSpace;
  BodyInterface& bi = w->physics.GetBodyInterface();
  l.hold = static_cast<FixedConstraint*>(bi.CreateConstraint(&s, w->things[l.body].id, w->things[l.ready].id));
  w->physics.AddConstraint(l.hold);
  return true;
}

// Each loader the drive team uses starts with a pin in it (RSC4: loads start off the field - the first is dropped in
// at the start, long before the robot comes for it). Its bottom stands on whatever's under the chute's middle
void setupLoaders() {
  NotRobot filter;
  for (auto& l : w->loaders) {
    RRayCast ray{at(l.x, l.y, 12), Vec3(0, 0, float(-13 * IN))};
    RayCastResult hit;
    l.spot_z = w->physics.GetNarrowPhaseQuery().CastRay(ray, hit, {}, filter) ? 12 - hit.mFraction * 13 : 0;
    loadPin(l);
  }
}

// Whether anything that moves (a piece, the robot's claw or what it's holding) is in a loader's chute, up to where a
// combo standing in it reaches
bool chuteEmpty(const Loader& l) {
  const double height = 10;
  CylinderShapeSettings chute(float(height / 2 * IN), float((LOADER_IN / 2 - 0.05) * IN), 0.002f);
  RefConst<Shape> shape = chute.Create().Get();
  RMat44 where = RMat44::sRotationTranslation(Quat::sRotation(Vec3::sAxisX(), float(PI / 2)), at(l.x, l.y, l.spot_z + 0.1 + height / 2));
  CollideShapeSettings settings;
  AnyHitCollisionCollector<CollideShapeCollector> hit;
  MovingOnly moving;
  w->physics.GetNarrowPhaseQuery().CollideShape(shape, Vec3::sReplicate(1), where, settings, RVec3::sZero(), hit, {}, moving);
  return !hit.HadHit();
}

// Match loading: once the claw has taken a loader's pin out and the chute's empty, the drive team drops in the next.
// (Dropped in while the held piece was still coming out of the chute, the two pieces got stuck in each other)
void serviceLoaders() {
  for (auto& l : w->loaders) {
    if (l.ready >= 0 || w->now - l.taken_at < l.wait) continue;
    if (!chuteEmpty(l)) continue;
    if (loadPin(l))
      event(w->now, std::string(l.x > 0 ? "east" : "west") + " red loader: " + (w->nested.count(l.ready) ? "combo" : "bare pin") +
                        " in (" + std::to_string(w->match_loads) + " match loads left)");
    else if (l.taken_at > -1e8) {
      event(w->now, "out of match loads");
      l.taken_at = -1e9;
    }
  }
}

// The claw took a loader's pin: the loader lets go of it
void takenFromLoader(int pin) {
  for (auto& l : w->loaders)
    if (l.ready == pin) {
      w->physics.RemoveConstraint(l.hold);
      l.hold = nullptr;
      l.ready = -1;
      l.taken_at = w->now;
      const RealismModel& r = w->options.realism;
      l.wait = 0.3 + w->load_rng.uniform(0, r.error(r.load_delay_s));
    }
}

// ============================================================================
// ROBOT
// ============================================================================
// A collision piece of a robot body (robot-frame inches): a box (center c, half sizes h, turned q), or a convex piece of
// a part (hull: its corners; c the middle of their bounds). lb: a part of known weight (0: shares the rest by volume)
struct BoxSpec {
  double c[3] = {0, 0, 0}, h[3] = {0, 0, 0}, q[4] = {0, 0, 0, 1};
  std::vector<Vec3> hull;
  double lb = 0;
};

// The piece as a Jolt shape (meters)
Ref<ConvexShape> pieceShape(const BoxSpec& b) {
  if (b.hull.empty()) {
    float r = std::min(float(std::min({b.h[0], b.h[1], b.h[2]}) * IN * 0.5), 0.001f);  // As box()
    return new BoxShape(Vec3(float(b.h[0] * IN), float(b.h[1] * IN), float(b.h[2] * IN)), r);
  }
  Array<Vec3> corners;
  for (Vec3 p : b.hull) corners.push_back(p * float(IN));
  ShapeSettings::ShapeResult result = ConvexHullShapeSettings(corners, 0.001f).Create();
  if (result.HasError()) { std::fprintf(stderr, "robot shape: %s\n", result.GetError().c_str()); std::exit(2); }
  return static_cast<ConvexShape*>(result.Get().GetPtr());
}
double pieceVolume(const BoxSpec& b) {
  return b.hull.empty() ? 8 * b.h[0] * b.h[1] * b.h[2] : pieceShape(b)->GetVolume() / (IN * IN * IN);
}

bool readShapes(const std::string& path, std::map<std::string, std::vector<BoxSpec>>& boxes, std::map<std::string, Vec>& origins) {
  std::ifstream in(path);
  if (!in) return false;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream s(line);
    std::string word;
    s >> word;
    if (word == "cad_to_robot") {
      for (double& v : w->cad_to_robot) s >> v;
      w->has_cad = true;
    } else if (word == "origin") {
      std::string body;
      Vec v;
      s >> body >> v.x >> v.y >> v.z;
      origins[body] = v;
    } else if (word == "box") {
      std::string body;
      BoxSpec b;
      s >> body >> b.c[0] >> b.c[1] >> b.c[2] >> b.h[0] >> b.h[1] >> b.h[2] >> b.q[0] >> b.q[1] >> b.q[2] >> b.q[3];
      boxes[body].push_back(b);
    } else if (word == "hull") {
      std::string body;
      int n = 0;
      BoxSpec b;
      s >> body >> n;
      Vec3 lo = Vec3::sReplicate(1e9f), hi = Vec3::sReplicate(-1e9f);
      for (int k = 0; k < n; k++) {
        double x, y, z;
        s >> x >> y >> z;
        b.hull.push_back(Vec3(float(x), float(y), float(z)));
        lo = Vec3::sMin(lo, b.hull.back());
        hi = Vec3::sMax(hi, b.hull.back());
      }
      for (int k = 0; k < 3; k++) b.c[k] = (lo[k] + hi[k]) / 2;
      boxes[body].push_back(b);
    }
  }
  return true;
}

// A plain robot for when there's no CAD: chassis box, a tower carriage, an arm and a claw
void defaultShapes(std::map<std::string, std::vector<BoxSpec>>& boxes, std::map<std::string, Vec>& origins) {
  double hw = w->body.width_in / 2, hl = w->body.length_in / 2;
  boxes["chassis"].push_back({{0, 0, 2.0}, {hw, hl, 1.6}, {0, 0, 0, 1}});
  boxes["carriage"].push_back({{0, -0.5, 10}, {1.5, 1.0, 4}, {0, 0, 0, 1}});
  boxes["arm"].push_back({{0, 2.5, 11}, {0.5, 4.0, 0.5}, {0, 0, 0, 1}});
  boxes["claw"].push_back({{0, 6.5, 7.7}, {1.2, 1.2, 1.5}, {0, 0, 0, 1}});
  origins["arm"] = {0, -0.5, 14.4};
  origins["claw"] = {0, 5.5, 7.7};
}

// The pieces as one shape: known parts at their weight, the rest at density (kg/m3) - so its mass is where it really is
RefConst<Shape> compoundOf(const std::vector<BoxSpec>& list, double density) {
  StaticCompoundShapeSettings compound;
  for (const BoxSpec& b : list) {
    Ref<ConvexShape> part = pieceShape(b);
    double m3 = part->GetVolume();
    part->SetDensity(float(b.lb > 0 ? b.lb * 0.4536 / m3 : density));
    if (b.hull.empty())
      compound.AddShape(Vec3(float(b.c[0] * IN), float(b.c[1] * IN), float(b.c[2] * IN)),
                        Quat(float(b.q[0]), float(b.q[1]), float(b.q[2]), float(b.q[3])).Normalized(), part);
    else
      compound.AddShape(Vec3::sZero(), Quat::sIdentity(), part);  // Its corners are where they are on the robot
  }
  ShapeSettings::ShapeResult result = compound.Create();
  if (result.HasError()) { std::fprintf(stderr, "robot shape: %s\n", result.GetError().c_str()); std::exit(2); }
  return result.Get();
}

bool buildRobot(const std::string& shapes_path, std::string& error) {
  std::map<std::string, std::vector<BoxSpec>> boxes;
  std::map<std::string, Vec> origins;
  if (!readShapes(shapes_path, boxes, origins)) defaultShapes(boxes, origins);
  if (boxes["chassis"].empty()) { error = "no chassis shapes in " + shapes_path; return false; }
  w->arm_pivot = origins.count("arm") ? origins["arm"] : Vec{0, 0, 14};
  w->claw_pivot = origins.count("claw") ? origins["claw"] : Vec{0, 5, 8};
  const BodyModel& b = w->body;
  bool wheeled = b.detail >= 1 && !b.wheels.empty();
  bool stages = b.detail >= 1 && !boxes["mid"].empty() && !boxes["carriage"].empty();
  if (wheeled) {
    // The wheels (and the gears on them) are their own bodies: out of the chassis's shapes
    auto& chassis = boxes["chassis"];
    chassis.erase(std::remove_if(chassis.begin(), chassis.end(), [&](const BoxSpec& box) {
      for (const BodyModel::Wheel& wh : b.wheels)
        if (std::fabs(box.c[0] - wh.x) < wh.width / 2 + 0.35 && std::hypot(box.c[1] - wh.y, box.c[2] - wh.z) < wh.diameter / 2) return true;
      return false;
    }), chassis.end());
    // The wheels carry the robot: the CAD's boxes are loose around its parts, and some (standoffs, a motor's box)
    // reached to the floor and held the chassis up on frictionless contacts, taking the tires' weight and grip. Nothing
    // but the wheels comes closer to the floor than the ground clearance
    double floor = 1e9;
    for (const BodyModel::Wheel& wh : b.wheels) floor = std::min(floor, wh.z - wh.diameter / 2);
    double lowest = floor + b.ground_clearance_in;
    std::vector<BoxSpec> kept;
    for (BoxSpec box : chassis) {
      if (!box.hull.empty()) {
        // A convex piece: its corners under the clearance cut up to it
        double bottom = 1e9, top = -1e9;
        for (Vec3 p : box.hull) bottom = std::min(bottom, double(p.GetZ())), top = std::max(top, double(p.GetZ()));
        if (top < lowest + 0.05) continue;
        if (bottom < lowest)
          for (Vec3& p : box.hull) p.SetZ(std::max(p.GetZ(), float(lowest)));
        kept.push_back(box);
        continue;
      }
      Quat q = Quat(float(box.q[0]), float(box.q[1]), float(box.q[2]), float(box.q[3])).Normalized();
      Vec3 axes[3] = {q * Vec3::sAxisX(), q * Vec3::sAxisY(), q * Vec3::sAxisZ()};
      double reach = 0;
      int up = 0;
      for (int k = 0; k < 3; k++) {
        reach += std::fabs(axes[k].GetZ()) * box.h[k];
        if (std::fabs(axes[k].GetZ()) > std::fabs(axes[up].GetZ())) up = k;
      }
      double bottom = box.c[2] - reach, top = box.c[2] + reach;
      if (bottom >= lowest) { kept.push_back(box); continue; }
      if (top < lowest + 0.05) continue;  // All of it under the clearance
      if (std::fabs(axes[up].GetZ()) > 0.999) {
        // Upright: cut its bottom off at the clearance
        double cut = (lowest - bottom) / 2;
        box.h[up] -= cut;
        box.c[2] += cut;
      } else {
        box.c[2] += lowest - bottom;  // Tilted: lifted clear
      }
      kept.push_back(box);
    }
    chassis = kept;
  }

  // Mass: the V5 motors (the CAD's 2.26 x 2.82 x 1.30 in boxes) at their 0.342 lb each (VEX's spec); the rest of the
  // robot's weight, less the wheels and pods, shared by volume. (All by volume, the drive's six motors - a sixth of the
  // robot, an inch and a half off the floor - got 0.55 lb between them, and its center of mass sat 4.9 in up)
  const double LB = 0.4536;
  std::map<std::string, double> volume, known;
  double total = 0, known_total = 0;
  for (const char* name : {"chassis", "mid", "carriage", "arm", "claw", "toggler"}) {
    if (boxes[name].empty() || (!strcmp(name, "mid") && !stages)) continue;
    volume[name] = 0;
    for (BoxSpec& box : boxes[name]) {
      double h[3] = {box.h[0], box.h[1], box.h[2]};
      std::sort(h, h + 3);
      if (box.hull.empty() && std::fabs(h[0] - 0.65) < 0.1 && std::fabs(h[1] - 1.13) < 0.12 && std::fabs(h[2] - 1.41) < 0.12) box.lb = 0.342;
      if (box.lb > 0) known[name] += box.lb * LB;
      else volume[name] += pieceVolume(box);
    }
    total += volume[name];
    known_total += known[name];
  }
  double wheel_kg = b.wheel_lb * LB, pod_kg = b.pod_lb * LB;
  w->robot_mass = b.mass_lb * LB;
  double bodies_mass = w->robot_mass - (wheeled ? b.wheels.size() * wheel_kg + w->options.pods.size() * pod_kg : 0);
  // The body model's weights (mass.*: the CAD's parts at their materials) where it has them; the rest of the robot's
  // weight shared by volume. A weighed body's shapes only say how its weight is spread
  std::map<std::string, BodyModel::Mass> spec(b.masses.begin(), b.masses.end());
  for (auto& entry : volume)
    if (spec.count(entry.first) && spec[entry.first].lb >= 0) {
      bodies_mass -= spec[entry.first].lb * LB;
      total -= entry.second;
      known_total -= known[entry.first];
    }
  double density = (bodies_mass - known_total) / (total * IN * IN * IN);  // kg/m3 of the rest
  std::map<std::string, RefConst<Shape>> shapes;
  std::map<std::string, double> body_kg;
  for (auto& entry : volume) {
    shapes[entry.first] = compoundOf(boxes[entry.first], density);
    bool weighed = spec.count(entry.first) && spec[entry.first].lb >= 0;
    body_kg[entry.first] = weighed ? spec[entry.first].lb * LB : known[entry.first] + density * entry.second * IN * IN * IN;
  }
  // A body's center of mass where the body model has it. What rides on the chassis without a body of its own (the
  // wheels and pods at detail 0, the lift's middle stage without its stages) moves the chassis's with it, and adds to
  // its turning inertia
  for (auto& entry : spec) {
    if (!shapes.count(entry.first)) continue;
    const double* cg = entry.second.cg;
    Vec3 at_cg(float(cg[0] * IN), float(cg[1] * IN), float(cg[2] * IN));
    if (entry.first == "chassis") {
      double kg = body_kg["chassis"];
      Vec3 sum = at_cg * float(kg);
      auto ride = [&](double rider_kg, Vec p) {
        sum += toV(p) * float(rider_kg) - at_cg * float(rider_kg);  // its weight is the chassis's already: moved there
        Vec3 d = toV(p) - at_cg;
        if (entry.second.izz > 0) entry.second.izz += rider_kg * (d.GetX() * d.GetX() + d.GetY() * d.GetY());
      };
      if (!wheeled) {
        for (const BodyModel::Wheel& wh : b.wheels) ride(wheel_kg, {wh.x, wh.y, wh.z});
        for (const WorldOptions::Pod& pod : w->options.pods) ride(pod_kg, {pod.x, pod.y, pod.diameter / 2});
      }
      if (!stages && spec.count("mid")) {
        const double* m = spec["mid"].cg;
        ride(spec["mid"].lb * LB, {m[0], m[1], m[2]});
      }
      at_cg = sum / float(kg);
    }
    shapes[entry.first] = OffsetCenterOfMassShapeSettings(at_cg - shapes[entry.first]->GetCenterOfMass(), shapes[entry.first]).Create().Get();
  }
  double sx = w->options.start_x, sy = w->options.start_y;
  Quat start = headingQuat(w->options.start_heading);
  auto make = [&](const char* name) {
    if (!shapes.count(name)) return -1;
    double mass = std::max(0.05, body_kg[name]);
    int t = addThing(std::string("robot ") + name, K_ROBOT, shapes[name], sx, sy, 0.02, start, true, mass, 0.4, {}, L_ROBOT);
    BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[t].id);
    MotionProperties* motion = lock.GetBody().GetMotionProperties();
    motion->SetLinearDamping(0.0f);
    motion->SetAngularDamping(0.0f);
    lock.GetBody().SetAllowSleeping(false);
    if (spec.count(name) && spec[name].izz > 0) {
      // Its turning inertia as the body model has it: its shapes' spread, scaled to it
      MassProperties props = shapes[name]->GetMassProperties();
      props.ScaleToMass(float(mass));
      props.mInertia = props.mInertia * float(spec[name].izz / props.mInertia(2, 2));
      props.mInertia(3, 3) = 1.0f;
      motion->SetMassProperties(EAllowedDOFs::All, props);
    }
    return t;
  };
  w->chassis = make("chassis");
  w->mid = make("mid");
  w->carriage = make("carriage");
  w->arm = make("arm");
  w->claw = make("claw");
  w->toggler = make("toggler");
  if (w->toggler >= 0) {
    // Its rotors spin at up to the motor's 200 rpm (21 rad/s), on a robot turning at up to 12 rad/s
    BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[w->toggler].id);
    MotionProperties* motion = lock.GetBody().GetMotionProperties();
    motion->SetMaxAngularVelocity(60.0f);
    // Every motor on its shaft turns with it: their inertia through the chains, about its hinge (the robot's x, as built)
    const MechanismModel& m = w->body.toggler;
    double motors = (double)m.ports.size() + m.idle_motors;
    MassProperties props = lock.GetBody().GetShape()->GetMassProperties();
    props.ScaleToMass(1.0f / motion->GetInverseMass());
    props.mInertia(0, 0) += float(motors * m.motor_inertia * m.ratio * m.ratio);
    motion->SetMassProperties(EAllowedDOFs::All, props);
  }
  std::printf("Robot bodies (the body model's weights, the rest by CAD volume):");
  for (const char* name : {"chassis", "mid", "carriage", "arm", "claw", "toggler"})
    if (shapes.count(name)) std::printf(" %s %.2f lb", name, body_kg[name] / LB);
  if (wheeled) std::printf(", %zu wheels %.2f lb each, %zu tracking pods %.2f lb each", b.wheels.size(), b.wheel_lb, w->options.pods.size(), b.pod_lb);
  std::printf("\n");
  if (w->mid < 0) {
    // The lift's middle stage, not simulated: drawn halfway up the carriage's travel
    Thing t;
    t.name = "robot mid";
    t.kind = K_ROBOT;
    t.simulated = false;
    w->things.push_back(t);
    w->mid = (int)w->things.size() - 1;
  }
  BodyInterface& bi = w->physics.GetBodyInterface();
  auto toWorld = [&](Vec p) { return RVec3(at(sx, sy, 0.02)) + start * toV(p); };
  Vec3 lift_axis = start * Vec3::sAxisZ(), arm_axis = start * Vec3::sAxisX(), normal = start * Vec3::sAxisY();
  RVec3 pivot = toWorld(w->arm_pivot);  // Bodies are built at the CAD's pose
  if (w->carriage >= 0) {
    // The carriage on its slide: on the chassis, or (a cascade) on the middle stage, which slides on the chassis. Each
    // stage travels half the lift's height
    double top = (b.lift.top_deg > 0 ? b.lift.top_deg * b.lift.sensor_per_motor * b.lift.in_per_sensor_deg : 30) * IN;
    auto slide = [&](int from, int to, double travel) {
      SliderConstraintSettings s;
      s.mSpace = EConstraintSpace::WorldSpace;
      s.mAutoDetectPoint = true;
      s.SetSliderAxis(lift_axis);
      s.mLimitsMin = 0;
      s.mLimitsMax = float(travel);
      s.mMaxFrictionForce = float(b.lift.friction * 20);
      auto* joint = static_cast<SliderConstraint*>(bi.CreateConstraint(&s, w->things[from].id, w->things[to].id));
      w->physics.AddConstraint(joint);
      return joint;
    };
    if (w->things[w->mid].simulated) {
      w->mid_joint = slide(w->chassis, w->mid, top / 2);
      w->lift_joint = slide(w->mid, w->carriage, top / 2);
    } else {
      w->lift_joint = slide(w->chassis, w->carriage, top);
    }
  }
  // Wheel names: by side and end (the viewer's CAD nodes wheel_lf, wheel_lr, wheel_rf, wheel_rr); trackers by the way
  // they measure
  auto wheelName = [](const BodyModel::Wheel& wh) {
    return std::string(wh.side ? "r" : "l") + (wh.y > 1 ? "f" : wh.y < -1 ? "r" : "m");
  };
  auto podName = [](const WorldOptions::Pod& pod) { return std::string(pod.forward ? "vertical" : "horizontal"); };
  auto noDamping = [&](int t) {
    BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[t].id);
    lock.GetBody().GetMotionProperties()->SetLinearDamping(0.0f);
    lock.GetBody().GetMotionProperties()->SetAngularDamping(0.0f);
    lock.GetBody().SetAllowSleeping(false);
  };
  // A cylinder (Jolt's are along y) turned onto its axle: x or y of its body
  auto cylinder = [](double radius, double width, bool along_x) -> RefConst<Shape> {
    return RotatedTranslatedShapeSettings(Vec3::sZero(), along_x ? Quat::sRotation(Vec3::sAxisZ(), float(PI / 2)) : Quat::sIdentity(),
                                          new CylinderShapeSettings(float(width / 2 * IN), float(radius * IN), 0.002f))
        .Create().Get();
  };
  // Detail 1: an omni wheel's rollers as one ring on its hub (the hub stops short of the floor), sliding along the axle
  // against drag_n of the rollers' bushings
  auto addRing = [&](int hub, const std::string& name, double radius, double width, bool along_x, double kg, double drag_n) {
    RVec3 p;
    Quat r;
    bi.GetPositionAndRotation(w->things[hub].id, p, r);
    int ring = addThing(name, K_WHEEL, cylinder(radius, width, along_x), p.GetX() / IN, p.GetY() / IN, p.GetZ() / IN, r, true, kg, 1.0, {}, L_ROBOT);
    noDamping(ring);
    w->things[ring].record = false;
    Vec3 axle = along_x ? Vec3::sAxisX() : Vec3::sAxisY();
    SliderConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mAutoDetectPoint = true;
    s.SetSliderAxis(r * axle);
    s.mLimitsMin = float(-0.25 * IN);
    s.mLimitsMax = float(0.25 * IN);
    s.mMaxFrictionForce = float(drag_n);
    w->physics.AddConstraint(bi.CreateConstraint(&s, w->things[hub].id, w->things[ring].id));
    w->rings.push_back({ring, hub, axle});
  };
  if (wheeled) {
    // Drive wheels on their axles, each side's geared together
    std::vector<int> first(2, -1);
    for (size_t i = 0; i < b.wheels.size(); i++) {
      const BodyModel::Wheel& wh = b.wheels[i];
      double r = wh.diameter / 2;
      bool rollers = b.detail >= 2 && wh.rollers > 0;
      double roller_r = rollers ? std::min(0.3, r / 4) : 0;
      // The hub: a cylinder along the axle (robot x), short of the floor - its rollers touch it
      double hub_r = rollers ? r - 2 * roller_r : r - 0.3;
      RVec3 center = toWorld({wh.x, wh.y, wh.z});
      std::string label = wheelName(wh);
      int t = addThing("robot wheel " + label, K_WHEEL, cylinder(hub_r, wh.width, true), center.GetX() / IN, center.GetY() / IN,
                       center.GetZ() / IN, start, true, wheel_kg * 0.7, 1.0, {}, L_ROBOT);
      noDamping(t);
      w->wheel_nodes.push_back({"wheel_" + label, t});
      // One row of rollers touches at a time: a ring half the wheel's width
      if (!rollers) addRing(t, "robot rollers " + label, r, wh.width / 2, true, wheel_kg * 0.3, b.roller_drag * w->robot_mass * G / b.wheels.size());
      HingeConstraintSettings h;
      h.mSpace = EConstraintSpace::WorldSpace;
      h.mPoint1 = h.mPoint2 = center;
      h.mHingeAxis1 = h.mHingeAxis2 = arm_axis;
      h.mNormalAxis1 = h.mNormalAxis2 = normal;
      auto* axle = static_cast<HingeConstraint*>(bi.CreateConstraint(&h, w->things[w->chassis].id, w->things[t].id));
      w->physics.AddConstraint(axle);
      w->wheels.push_back({t, wh.side, axle});
      if (first[wh.side] < 0) {
        first[wh.side] = (int)w->wheels.size() - 1;
      } else {
        // Same side: geared to its first wheel, turning the same way
        const World::WheelBody& lead = w->wheels[first[wh.side]];
        GearConstraintSettings g;
        g.mSpace = EConstraintSpace::WorldSpace;
        // Jolt's gear: angle 1 = -ratio * angle 2, both its hinges' angles (about the same axis here). With the second
        // axis reversed and ratio 1 its speed and angle parts disagreed, and the two wheels turned freely against each other
        g.mHingeAxis1 = arm_axis;
        g.mHingeAxis2 = arm_axis;
        g.mRatio = -1;
        auto* gear = static_cast<GearConstraint*>(bi.CreateConstraint(&g, w->things[lead.thing].id, w->things[t].id));
        gear->SetConstraints(lead.axle, axle);
        w->physics.AddConstraint(gear);
      }
      if (rollers) {
        // Its rollers, in two rows offset by half a roller, each spinning on its own axle around the rim
        // Each a barrel along its axle (shape y), its outside on the wheel's circle - so the wheel rolls on a round rim,
        // not over the ends of cylinders. A row's rollers fill 90% of their share of it
        int n = wh.rollers;
        double kg = wheel_kg * 0.3 / n, ring = r - roller_r, half_len = ring * std::sin(PI / (n / 2)) * 0.9;
        std::vector<Vec3> barrel;
        for (int j = -3; j <= 3; j++) {
          double s = half_len * j / 3, rho = std::sqrt(r * r - s * s) - ring;
          for (int a = 0; a < 32; a++)
            barrel.push_back(Vec3(float(rho * std::cos(2 * PI * a / 32) * IN), float(s * IN), float(rho * std::sin(2 * PI * a / 32) * IN)));
        }
        RefConst<Shape> roller = hull(barrel);
        for (int k = 0; k < n; k++) {
          double phi = 2 * PI * k / n, row = (k % 2 ? 1 : -1) * wh.width / 4;
          Vec local{wh.x + row, wh.y + ring * std::sin(phi), wh.z - ring * std::cos(phi)};
          Quat tangent = start * Quat::sRotation(Vec3::sAxisX(), float(phi));  // Its axle (shape y) along the rim
          RVec3 at_world = toWorld(local);
          int rt = addThing("robot roller " + label + " " + std::to_string(k + 1), K_WHEEL, roller, at_world.GetX() / IN, at_world.GetY() / IN,
                            at_world.GetZ() / IN, tangent, true, kg, 1.0, {}, L_ROBOT);
          w->things[rt].record = false;
          {
            // A 2 g roller under a 6 kg robot: the solver needs it a little less twitchy than it really is - its turning
            // inertia raised to 1e-6 kg m2 (~20x; as mass sideways that's 17 g against the robot's 5.7 kg)
            BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[rt].id);
            lock.GetBody().SetAllowSleeping(false);
            lock.GetBody().GetMotionProperties()->SetInverseInertia(Vec3::sReplicate(1.0e6f), Quat::sIdentity());
          }
          HingeConstraintSettings rh;
          rh.mSpace = EConstraintSpace::WorldSpace;
          rh.mPoint1 = rh.mPoint2 = at_world;
          rh.mHingeAxis1 = rh.mHingeAxis2 = tangent * Vec3::sAxisY();
          rh.mNormalAxis1 = rh.mNormalAxis2 = tangent * Vec3::sAxisZ();
          // A roller's bushing: the same drag rolling sideways as detail 1's ring, at the roller's radius, of the load on
          // it (step() keeps it up to date; to start, a row's share of the wheel's)
          double drag_m = b.roller_drag * roller_r * IN;
          rh.mMaxFrictionTorque = float(drag_m * w->robot_mass * G / b.wheels.size() / 2);
          rh.mNumVelocityStepsOverride = 30;
          rh.mNumPositionStepsOverride = 10;
          auto* roller_axle = static_cast<HingeConstraint*>(bi.CreateConstraint(&rh, w->things[t].id, w->things[rt].id));
          w->physics.AddConstraint(roller_axle);
          w->roller_axles.push_back({roller_axle, drag_m});
        }
      }
    }
    // Tracking wheels (2 in omnis) on sprung pods: hinged to the chassis arm_in ahead of the wheel (along the way it
    // measures), a spring pulling the wheel down
    for (const WorldOptions::Pod& pod : w->options.pods) {
      double r = pod.diameter / 2;
      Vec roll = pod.forward ? Vec{0, 1, 0} : Vec{1, 0, 0};
      Vec3 axle_local = pod.forward ? Vec3::sAxisX() : Vec3::sAxisY();
      Vec wheel{pod.x, pod.y, r}, hinge{pod.x + roll.x * b.pod_arm_in, pod.y + roll.y * b.pod_arm_in, r};
      Vec middle{(wheel.x + hinge.x) / 2, (wheel.y + hinge.y) / 2, r};
      RefConst<Shape> bar = box(pod.forward ? 0.15 : b.pod_arm_in / 2, pod.forward ? b.pod_arm_in / 2 : 0.15, 0.15);
      RVec3 mw = toWorld(middle), ww = toWorld(wheel), hw = toWorld(hinge);
      std::string label = podName(pod);
      int arm = addThing("robot pod " + label, K_ROBOT, bar, mw.GetX() / IN, mw.GetY() / IN, mw.GetZ() / IN, start, true, pod_kg / 2, 0.0, {}, L_ROBOT);
      int wt = addThing("robot tracker " + label, K_WHEEL, cylinder(r - 0.2, 0.4, pod.forward), ww.GetX() / IN, ww.GetY() / IN, ww.GetZ() / IN,
                        start, true, pod_kg * 0.35, 1.0, {}, L_ROBOT);
      for (int t : {arm, wt}) {
        BodyLockWrite lock(w->physics.GetBodyLockInterface(), w->things[t].id);
        lock.GetBody().GetMotionProperties()->SetAngularDamping(0.0f);
        lock.GetBody().SetAllowSleeping(false);
      }
      addRing(wt, "robot tracker rollers " + label, r, 0.4, pod.forward, pod_kg * 0.15, b.roller_drag * b.pod_spring_lbf * LB * G);
      Vec3 axle = start * axle_local, across = start * (pod.forward ? Vec3::sAxisY() : Vec3::sAxisX());
      HingeConstraintSettings h;
      h.mSpace = EConstraintSpace::WorldSpace;
      h.mPoint1 = h.mPoint2 = hw;
      h.mHingeAxis1 = h.mHingeAxis2 = axle;
      h.mNormalAxis1 = h.mNormalAxis2 = across;
      h.mLimitsMin = -0.35f;
      h.mLimitsMax = 0.35f;
      w->physics.AddConstraint(bi.CreateConstraint(&h, w->things[w->chassis].id, w->things[arm].id));
      h.mPoint1 = h.mPoint2 = ww;
      h.mLimitsMin = -JPH_PI;
      h.mLimitsMax = JPH_PI;
      w->physics.AddConstraint(bi.CreateConstraint(&h, w->things[arm].id, w->things[wt].id));
      w->pods.push_back({arm, wt, hinge, wheel, roll, r, b.pod_spring_lbf * LB * G});
    }
  } else {
    // Detail 0: the wheels drawn on the chassis, turned by the drive model's wheels and tracking wheels
    auto drawnWheel = [&](const std::string& name, Vec at, Vec3 roll_axis, double radius, int side) {
      Thing t;
      t.name = name;
      t.kind = K_WHEEL;
      t.simulated = false;
      t.drawn = (int)w->drawn.size();
      w->drawn.push_back({at, roll_axis, radius});
      w->drawn_side.push_back(side);
      w->things.push_back(t);
      return (int)w->things.size() - 1;
    };
    for (const BodyModel::Wheel& wh : b.wheels) {
      std::string label = wheelName(wh);
      int t = drawnWheel("robot wheel " + label, {wh.x, wh.y, wh.z}, -Vec3::sAxisX(), wh.diameter / 2, wh.side);
      w->wheel_nodes.push_back({"wheel_" + label, t});
    }
    for (const WorldOptions::Pod& pod : w->options.pods)
      drawnWheel("robot tracker " + podName(pod), {pod.x, pod.y, pod.diameter / 2}, pod.forward ? -Vec3::sAxisX() : Vec3::sAxisY(),
                 pod.diameter / 2, -1);
  }
  // The arm at degrees from the front stop: turned this far from the CAD's pose (arm.cad_angle)
  auto armTurn = [&](double degrees) { return Quat::sRotation(arm_axis, float((degrees - w->body.arm.cad_angle) * PI / 180)); };
  // Where the claw's pivot is with the arm at degrees from the front stop
  auto clawPivotAfter = [&](double degrees) { return pivot + armTurn(degrees) * Vec3(toWorld(w->claw_pivot) - pivot); };
  // Puts the arm at degrees from the front stop. A chain keeps the claw level wherever the arm is (its pivot's sprocket
  // fixed to the carriage, 1:1 to the claw's): turned claw.yaw about the vertical through its pivot from the CAD's facing,
  // then tilt degrees jaws-down by its tilt cylinders
  Quat claw_rest = start * Quat::sRotation(Vec3::sAxisZ(), float(w->body.claw.yaw_deg * PI / 180));
  w->claw_tilt_sign = (claw_rest * Vec3::sAxisX()).Dot(arm_axis) > 0 ? 1 : -1;
  auto placeArm = [&](double degrees, double tilt) {
    Quat turn = armTurn(degrees);
    bi.SetPositionAndRotation(w->things[w->arm].id, pivot + turn * Vec3(toWorld({0, 0, 0}) - pivot), turn * start, EActivation::Activate);
    if (w->claw < 0) return;
    Quat r = Quat::sRotation(arm_axis, float(w->claw_tilt_sign * tilt * PI / 180)) * claw_rest;
    bi.SetPositionAndRotation(w->things[w->claw].id, clawPivotAfter(degrees) - r * toV(w->claw_pivot), r, EActivation::Activate);
  };
  w->arm_mid_deg = w->body.arm.back_stop / 2;
  if (w->arm >= 0) {
    placeArm(w->arm_mid_deg, 0);
    HingeConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mPoint1 = s.mPoint2 = toWorld(w->arm_pivot);
    s.mHingeAxis1 = s.mHingeAxis2 = arm_axis;
    s.mNormalAxis1 = s.mNormalAxis2 = normal;
    s.mLimitsMin = float(-w->arm_mid_deg * PI / 180);
    s.mLimitsMax = float((w->body.arm.back_stop - w->arm_mid_deg) * PI / 180);
    int parent = w->carriage >= 0 ? w->carriage : w->chassis;
    w->arm_joint = static_cast<HingeConstraint*>(bi.CreateConstraint(&s, w->things[parent].id, w->things[w->arm].id));
    w->physics.AddConstraint(w->arm_joint);
  }
  if (w->claw >= 0) {
    HingeConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mPoint1 = s.mPoint2 = clawPivotAfter(w->arm_mid_deg);
    s.mHingeAxis1 = s.mHingeAxis2 = arm_axis;
    s.mNormalAxis1 = s.mNormalAxis2 = normal;
    // The leveling chain and the tilt cylinders: a stiff hold on the claw's angle
    s.mMotorSettings = MotorSettings(25.0f, 1.0f);
    s.mMotorSettings.SetTorqueLimit(30.0f);
    w->claw_joint = static_cast<HingeConstraint*>(bi.CreateConstraint(&s, w->things[w->arm >= 0 ? w->arm : w->chassis].id, w->things[w->claw].id));
    w->claw_joint->SetMotorState(EMotorState::Position);
    w->claw_joint->SetTargetAngle(0);
    w->physics.AddConstraint(w->claw_joint);
  }
  // The toggler's rotors on their center screws across the intake end, turning on and on. The drive team sets the robot
  // down with its flaps clear of the field: against a toggle, the flaps as the CAD has them reach into it - turned round
  // their hinge the least way that's clear
  if (w->toggler >= 0) {
    BodyID id = w->things[w->toggler].id;
    RVec3 hinge = toWorld(origins["toggler"]);
    RMat44 where;
    RefConst<Shape> rotor;
    {
      BodyLockRead lock(w->physics.GetBodyLockInterface(), id);
      where = lock.GetBody().GetCenterOfMassTransform();
      rotor = lock.GetBody().GetShape();
    }
    RobotBlockers blockers;
    auto clearAt = [&](double a) {
      RMat44 turned = RMat44::sTranslation(hinge) * RMat44::sRotation(Quat::sRotation(arm_axis, float(a))) * RMat44::sTranslation(-hinge) * where;
      CollideShapeSettings settings;
      ClosestHitCollisionCollector<CollideShapeCollector> hit;
      w->physics.GetNarrowPhaseQuery().CollideShape(rotor, Vec3::sReplicate(1), turned, settings, RVec3::sZero(), hit, {}, blockers);
      return !hit.HadHit() || hit.mHit.mPenetrationDepth < 0.0005f;
    };
    for (int k = 0; k <= 36; k++) {
      double a = (k % 2 ? 1 : -1) * ((k + 1) / 2) * 5 * PI / 180;
      if (!clearAt(a)) continue;
      Quat r = Quat::sRotation(arm_axis, float(a));
      RVec3 p;
      Quat q;
      bi.GetPositionAndRotation(id, p, q);
      bi.SetPositionAndRotation(id, hinge + r * Vec3(p - hinge), (r * q).Normalized(), EActivation::Activate);
      break;
    }
    HingeConstraintSettings s;
    s.mSpace = EConstraintSpace::WorldSpace;
    s.mPoint1 = s.mPoint2 = toWorld(origins["toggler"]);
    s.mHingeAxis1 = s.mHingeAxis2 = arm_axis;
    s.mNormalAxis1 = s.mNormalAxis2 = normal;
    w->toggler_joint = static_cast<HingeConstraint*>(bi.CreateConstraint(&s, w->things[w->chassis].id, w->things[w->toggler].id));
    w->physics.AddConstraint(w->toggler_joint);
  }
  // The arm starts where the body model says, the claw turned as its tilt port off has it
  w->claw_tilt = w->body.claw.tilt_off_deg;
  if (w->arm >= 0) placeArm(w->body.arm.start_angle, w->claw_tilt);
  // A preload: a pin standing in the middle of the jaws, held there: they're shut while the grip port is off, as when
  // the robot's turned on
  if (w->body.claw.preload && w->claw >= 0 && w->pin_shape) {
    RVec3 cp;
    Quat cr;
    bi.GetPositionAndRotation(w->things[w->claw].id, cp, cr);
    const double* b = w->grip_box;
    Vec3 middle = Vec3(cp) / float(IN) + cr * Vec3(float((b[0] + b[1]) / 2), float((b[2] + b[3]) / 2), float((b[4] + b[5]) / 2));
    addPin(middle.GetX(), middle.GetY(), middle.GetZ() - w->pin_length / 2, Quat::sIdentity(), RED, YELLOW);
    w->things.back().name = "preload";
    if (!w->claw_open) tryGrip();
  }
  // The whole robot (its bodies as they start): its center of mass, and its turning inertia about the vertical through it
  double mass = 0, turning = 0;
  Vec3 center = Vec3::sZero();
  std::vector<std::pair<double, Vec3>> parts;
  for (size_t t = 0; t < w->things.size(); t++) {
    if (!robotKind(w->things[t].kind) || !w->things[t].simulated) continue;
    BodyLockRead lock(w->physics.GetBodyLockInterface(), w->things[t].id);
    const Body& body = lock.GetBody();
    double kg = 1.0 / body.GetMotionProperties()->GetInverseMass();
    Vec3 p(body.GetCenterOfMassPosition());
    parts.push_back({kg, p});
    mass += kg;
    center += p * float(kg);
    turning += body.GetInverseInertia().Inversed3x3()(2, 2);
  }
  center /= float(mass);
  for (auto& part : parts) {
    Vec3 d = part.second - center;
    turning += part.first * (d.GetX() * d.GetX() + d.GetY() * d.GetY());
  }
  w->robot_inertia_z = turning;
  Vec3 cg = start.Conjugated() * (center / float(IN) - Vec3(float(sx), float(sy), 0.02f));
  std::printf("Robot: %.2f kg, center of mass %.2f in right, %.2f forward, %.2f up, turning inertia %.3f kg m2\n", mass, cg.GetX(),
              cg.GetY(), cg.GetZ(), turning);
  return true;
}

// A pin's bottom center (field inches) and the direction from its bottom to its tip
void pinLine(int t, Vec& bottom, Vec& axis) {
  RVec3 p;
  Quat r;
  w->physics.GetBodyInterface().GetPositionAndRotation(w->things[t].id, p, r);
  Vec3 b = Vec3(p) / float(IN) + r * w->pin_bottom;
  Vec3 a = r * w->pin_axis;
  bottom = {b.GetX(), b.GetY(), b.GetZ()};
  axis = {a.GetX(), a.GetY(), a.GetZ()};
}

Quat chassisRotation();
RVec3 robotToWorld(Vec p);

void bodyPose(int t, double out[7]) {
  const Thing& thing = w->things[t];
  if (thing.drawn >= 0) {
    // A drawn wheel: on its axle on the chassis, turned as far as it's rolled
    const World::DrawnWheel& d = w->drawn[thing.drawn];
    Quat r = chassisRotation();
    RVec3 p = robotToWorld(d.at);
    Quat q = (r * Quat::sRotation(d.roll_axis, float(d.angle))).Normalized();
    out[0] = p.GetX() / IN; out[1] = p.GetY() / IN; out[2] = p.GetZ() / IN;
    out[3] = q.GetX(); out[4] = q.GetY(); out[5] = q.GetZ(); out[6] = q.GetW();
    return;
  }
  if (!thing.simulated) {
    // The middle stage: the chassis, raised half the carriage's height
    double chassis[7];
    bodyPose(w->chassis, chassis);
    Quat r{float(chassis[3]), float(chassis[4]), float(chassis[5]), float(chassis[6])};
    Vec3 up = r * Vec3(0, 0, float(carriageHeight() / 2));
    for (int k = 0; k < 7; k++) out[k] = chassis[k];
    out[0] += up.GetX(); out[1] += up.GetY(); out[2] += up.GetZ();
    return;
  }
  RVec3 p;
  Quat r;
  w->physics.GetBodyInterface().GetPositionAndRotation(thing.id, p, r);
  out[0] = p.GetX() / IN; out[1] = p.GetY() / IN; out[2] = p.GetZ() / IN;
  out[3] = r.GetX(); out[4] = r.GetY(); out[5] = r.GetZ(); out[6] = r.GetW();
}

Quat chassisRotation() {
  RVec3 p;
  Quat r;
  w->physics.GetBodyInterface().GetPositionAndRotation(w->things[w->chassis].id, p, r);
  return r;
}
RVec3 chassisOrigin() { return w->physics.GetBodyInterface().GetPosition(w->things[w->chassis].id); }
RVec3 robotToWorld(Vec p) { return chassisOrigin() + chassisRotation() * toV(p); }

// Placed pins and cups per goal (SC2): its stack
std::string placedSummary(int* pins_total, int* cups_total) {
  std::ostringstream s;
  int pins = 0, cups = 0;
  for (const GoalInfo& g : w->goals) {
    if (g.stack.empty()) continue;
    int p = 0;
    for (int t : g.stack) p += w->things[t].kind == K_PIN;
    s << (pins + cups ? ", " : "") << g.name << ": " << p << " pins, " << g.stack.size() - p << " cups";
    pins += p;
    cups += (int)g.stack.size() - p;
  }
  *pins_total = pins;
  *cups_total = cups;
  return s.str();
}

std::string fmt(double v, int decimals) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, v);
  // Trim trailing zeros
  std::string s = buf;
  if (s.find('.') != std::string::npos) {
    while (!s.empty() && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s.pop_back();
  }
  return s == "-0" ? "0" : s;
}

std::string escape(const std::string& in) {
  std::string out;
  for (size_t i = 0; i < in.size(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') out += '\\';
    if (c == '<' && i + 1 < in.size() && in[i + 1] == '/') { out += "<\\/"; i++; continue; }
    out += c;
  }
  return out;
}

}  // namespace

// ============================================================================
// INTERFACE
// ============================================================================
bool setup(const BodyModel& body, const WorldOptions& options, const std::string& shapes_path, std::string& error) {
  RegisterDefaultAllocator();
  Factory::sInstance = new Factory();
  RegisterTypes();
  w = new World();
  w->body = body;
  w->options = options;
  w->piece_rng = RandomStream(options.seed, "pieces");
  w->load_rng = RandomStream(options.seed, "match loads");
  w->temp = std::make_unique<TempAllocatorImpl>(64 * 1024 * 1024);
  w->jobs = std::make_unique<JobSystemSingleThreaded>(cMaxPhysicsJobs);
  w->physics.Init(4096, 0, 16384, 16384, w->bp_layers, w->object_vs_bp, w->object_pairs);
  w->physics.SetGravity(Vec3(0, 0, float(-G)));
  w->physics.SetContactListener(&contacts);
  PhysicsSettings settings = w->physics.GetPhysicsSettings();
  settings.mPenetrationSlop = 0.0005f;
  settings.mSpeculativeContactDistance = 0.004f;
  settings.mNumVelocitySteps = 12;
  settings.mNumPositionSteps = 4;
  settings.mMinVelocityForRestitution = 0.3f;
  // A body found deep in another gets pushed out a little each step, not all at once (Jolt's default is up to 20 cm an
  // iteration): a robot pressed into a loader got pushed 6 in down through the floor in one step, and flung
  settings.mMaxPenetrationDistance = 0.005f;
  w->physics.SetPhysicsSettings(settings);
  if (body.claw.has_grip_box) std::copy(body.claw.grip_box, body.claw.grip_box + 6, w->grip_box);
  if (body.claw.has_sensor_pos) w->claw_sensor = {body.claw.sensor_pos[0], body.claw.sensor_pos[1], body.claw.sensor_pos[2]};
  buildField();
  if (!buildRobot(shapes_path, error)) return false;
  w->physics.OptimizeBroadPhase();
  w->heading = options.start_heading;
  w->last_yaw = options.start_heading;
  return true;
}

void clawStep();

void step(double dt) {
  w->touching_wall = false;
  BodyInterface& bi = w->physics.GetBodyInterface();
  Quat turn = chassisRotation();
  BodyID chassis = w->things[w->chassis].id;
  // Each tracking pod's spring pulls its wheel down, against the chassis
  for (const World::PodBody& pod : w->pods) {
    Vec3 down = turn * Vec3(0, 0, float(-pod.spring_n));
    RVec3 at_wheel = robotToWorld(pod.down_at);
    bi.AddForce(w->things[pod.arm].id, down, at_wheel);
    bi.AddForce(chassis, -down, at_wheel);
  }
  // A cascade lift: its rigging keeps the carriage as far up the middle stage as the middle stage is up the chassis
  if (w->mid_joint) {
    double gap = w->lift_joint->GetCurrentPosition() - w->mid_joint->GetCurrentPosition();
    Vec3 axis = turn * Vec3::sAxisZ();
    double gap_rate = (bi.GetLinearVelocity(w->things[w->carriage].id) - 2 * bi.GetLinearVelocity(w->things[w->mid].id) +
                       bi.GetLinearVelocity(chassis)).Dot(axis);
    Vec3 pull = axis * float(4000 * gap + 40 * gap_rate);  // N: a stiff, damped string (ESTIMATE)
    bi.AddForce(w->things[w->mid].id, pull);
    bi.AddForce(w->things[w->carriage].id, -pull);
  }
  for (ToggleInfo& t : w->toggles) t.touched = false;
  w->physics.Update(float(dt), 1, w->temp.get(), w->jobs.get());
  w->now += dt;
  updateToggles();
  // The toggler's turns, counted on past the hinge's half turn either way
  if (w->toggler_joint) {
    double now = w->toggler_joint->GetCurrentAngle();
    w->toggler_turned += std::remainder(now - w->toggler_last, 2 * PI);
    w->toggler_last = now;
  }
  // Each omni roller's bushing drags with the load its axle carried this step
  for (World::RollerAxle& roller : w->roller_axles)
    roller.hinge->SetMaxFrictionTorque(float(roller.drag_m * roller.hinge->GetTotalLambdaPosition().Length() / dt));
  // Each omni wheel's ring of rollers back around its hub (still sliding as it was: the next rollers take over)
  for (const World::RollerRing& ring : w->rings) {
    BodyID hub = w->things[ring.hub].id, id = w->things[ring.ring].id;
    Vec3 axle = bi.GetRotation(hub) * ring.axle;
    RVec3 p = bi.GetPosition(id);
    float off = Vec3(p - bi.GetPosition(hub)).Dot(axle);
    if (std::fabs(off) > 1e-6f) bi.SetPosition(id, p - axle * off, EActivation::DontActivate);
  }
  // The wheels' turns on their axles
  turn = chassisRotation();
  Vec3 spin_chassis = bi.GetAngularVelocity(chassis);
  for (World::WheelBody& wheel : w->wheels) {
    wheel.rate = (bi.GetAngularVelocity(w->things[wheel.thing].id) - spin_chassis).Dot(turn * -Vec3::sAxisX());
    wheel.angle += wheel.rate * dt;
  }
  for (World::PodBody& pod : w->pods) {
    Vec3 spin = bi.GetAngularVelocity(w->things[pod.wheel].id) - bi.GetAngularVelocity(w->things[pod.arm].id);
    Vec3 rolled = spin.Cross(turn * Vec3(0, 0, float(pod.radius * IN)));  // m/s at the wheel's center, rolling
    pod.travel += rolled.Dot(turn * toV(pod.roll) / float(IN)) / IN * dt;
  }
  // Keep the heading continuous
  Vec3 f = chassisRotation() * Vec3::sAxisY();
  double yaw = std::atan2(f.GetX(), f.GetY());
  w->heading += std::remainder(yaw - w->last_yaw, 2 * PI);
  w->last_yaw = yaw;
  // The claw keeps level, turned back by however far the arm has turned from the middle of its swing, and tilted
  if (w->claw_joint && w->arm_joint)
    w->claw_joint->SetTargetAngle(float(-w->arm_joint->GetCurrentAngle() + w->claw_tilt_sign * w->claw_tilt * PI / 180));
  clawStep();
  if (w->options.game_objects && w->now >= w->next_loader_check) {
    serviceLoaders();
    w->next_loader_check = w->now + 0.1;
  }
}

void chassisPose(double& x, double& y, double& heading, double& tilt_deg) {
  RVec3 p = chassisOrigin();
  x = p.GetX() / IN;
  y = p.GetY() / IN;
  heading = w->heading;
  Vec3 up = chassisRotation() * Vec3::sAxisZ();
  tilt_deg = std::acos(std::clamp(double(up.GetZ()), -1.0, 1.0)) * 180 / PI;
}

double turnRate() { return -w->physics.GetBodyInterface().GetAngularVelocity(w->things[w->chassis].id).GetZ(); }

Vec pointVelocity(Vec robot_point) {
  Vec3 v = w->physics.GetBodyInterface().GetPointVelocity(w->things[w->chassis].id, robotToWorld(robot_point));
  Vec3 local = chassisRotation().Conjugated() * v;
  return fromV(local);
}

Vec pointPosition(Vec robot_point) { return fromV(Vec3(robotToWorld(robot_point))); }

Vec intoRobotFrame(Vec field_vector) { return fromV(chassisRotation().Conjugated() * toV(field_vector)); }

void placeRobot(double x, double y, double heading) {
  BodyInterface& bi = w->physics.GetBodyInterface();
  double x0, y0, h0, tilt;
  chassisPose(x0, y0, h0, tilt);
  RVec3 c0 = chassisOrigin();
  Quat turn = headingQuat(heading) * headingQuat(h0).Conjugated();
  for (size_t t = 0; t < w->things.size(); t++) {
    bool carried = (int)t == w->held || (int)t == w->held_cup;
    if (!carried && (!robotKind(w->things[t].kind) || !w->things[t].simulated)) continue;
    RVec3 p;
    Quat r;
    bi.GetPositionAndRotation(w->things[t].id, p, r);
    Vec3 from = Vec3(p - c0);
    Vec3 flat = turn * Vec3(from.GetX(), from.GetY(), 0);
    RVec3 moved(float(x * IN) + flat.GetX(), float(y * IN) + flat.GetY(), p.GetZ());
    bi.SetPositionAndRotation(w->things[t].id, moved, (turn * r).Normalized(), EActivation::Activate);
    bi.SetLinearAndAngularVelocity(w->things[t].id, Vec3::sZero(), Vec3::sZero());
  }
  double change = std::remainder(heading - h0, 2 * PI);
  w->heading += change;
  w->last_yaw += change;
}

double wallShift(int wall) { return w->wall_shift[wall]; }

double robotMassKg() { return w->robot_mass; }

double inverseMassAt(Vec robot_point, Vec robot_dir) {
  // The whole robot as one rigid body turning about its center (its parts are joined)
  double rx = robot_point.x * IN, ry = robot_point.y * IN;
  double r_cross_n = rx * robot_dir.y - ry * robot_dir.x;
  return 1.0 / w->robot_mass + r_cross_n * r_cross_n / w->robot_inertia_z;
}

void addForce(Vec robot_point, Vec robot_force) {
  Quat r = chassisRotation();
  Vec3 f = r * Vec3(float(robot_force.x), float(robot_force.y), float(robot_force.z));
  w->physics.GetBodyInterface().AddForce(w->things[w->chassis].id, f, robotToWorld(robot_point));
}

bool touchingWall() { return w->touching_wall; }

bool hasLift() { return w->lift_joint != nullptr; }
double carriageHeight() {
  if (!w->lift_joint) return 0;
  return (w->lift_joint->GetCurrentPosition() + (w->mid_joint ? w->mid_joint->GetCurrentPosition() : 0)) / IN;
}

bool hasWheels() { return !w->wheels.empty(); }
double sideWheelAngle(int side) {
  double sum = 0;
  int n = 0;
  for (const World::WheelBody& wheel : w->wheels)
    if (wheel.side == side) { sum += wheel.angle; n++; }
  return n ? sum / n : 0;
}
double sideWheelRate(int side) {
  double sum = 0;
  int n = 0;
  for (const World::WheelBody& wheel : w->wheels)
    if (wheel.side == side) { sum += wheel.rate; n++; }
  return n ? sum / n : 0;
}
void driveSide(int side, double wheel_torque_nm, double drag_nm) {
  int n = 0;
  for (const World::WheelBody& wheel : w->wheels) n += wheel.side == side;
  if (!n) return;
  BodyInterface& bi = w->physics.GetBodyInterface();
  Vec3 torque = chassisRotation() * -Vec3::sAxisX() * float(wheel_torque_nm / n);
  for (const World::WheelBody& wheel : w->wheels) {
    if (wheel.side != side) continue;
    bi.AddTorque(w->things[wheel.thing].id, torque);
    bi.AddTorque(w->things[w->chassis].id, -torque);  // The motors push back on the chassis they're bolted to
    wheel.axle->SetMaxFrictionTorque(float(drag_nm / n));
  }
}
void rollDrawnWheels(int side, double inches) {
  for (size_t k = 0; k < w->drawn.size(); k++)
    if (w->drawn_side[k] == side) w->drawn[k].angle += inches / w->drawn[k].radius;
}
void rollDrawnTracker(int pod, double inches) {
  for (size_t k = 0; k < w->drawn.size(); k++)
    if (w->drawn_side[k] < 0 && pod-- == 0) { w->drawn[k].angle += inches / w->drawn[k].radius; return; }
}
void setTireGrip(double mu, std::function<double(double, double)> grip) {
  w->tire_mu = mu;
  w->tile_grip = std::move(grip);
}
double podTravelIn(int pod) {
  if (pod < 0 || pod >= (int)w->pods.size()) return 0;
  double travel = w->pods[pod].travel;
  w->pods[pod].travel = 0;
  return travel;
}
double carriageSpeed() {
  if (!w->lift_joint) return 0;
  BodyInterface& bi = w->physics.GetBodyInterface();
  Vec3 axis = chassisRotation() * Vec3::sAxisZ();
  Vec3 rel = bi.GetLinearVelocity(w->things[w->carriage].id) - bi.GetLinearVelocity(w->things[w->chassis].id);
  return rel.Dot(axis) / IN;
}
void addLiftForce(double newtons) {
  if (!w->lift_joint) return;
  Vec3 f = chassisRotation() * Vec3(0, 0, float(newtons));
  BodyInterface& bi = w->physics.GetBodyInterface();
  bi.AddForce(w->things[w->carriage].id, f);
  bi.AddForce(w->things[w->chassis].id, -f);
}

bool hasArm() { return w->arm_joint != nullptr; }
double armAngleDeg() { return w->arm_joint ? w->arm_joint->GetCurrentAngle() * 180 / PI + w->arm_mid_deg : 0; }
double armRateDps() {
  if (!w->arm_joint) return 0;
  BodyInterface& bi = w->physics.GetBodyInterface();
  int parent = w->carriage >= 0 ? w->carriage : w->chassis;
  Vec3 axis = chassisRotation() * Vec3::sAxisX();
  Vec3 rel = bi.GetAngularVelocity(w->things[w->arm].id) - bi.GetAngularVelocity(w->things[parent].id);
  return rel.Dot(axis) * 180 / PI;
}
void addArmTorque(double nm) {
  if (!w->arm_joint) return;
  Vec3 t = chassisRotation() * Vec3(float(nm), 0, 0);
  BodyInterface& bi = w->physics.GetBodyInterface();
  bi.AddTorque(w->things[w->arm].id, t);
  bi.AddTorque(w->things[w->carriage >= 0 ? w->carriage : w->chassis].id, -t);
}
void setArmFriction(double nm) { if (w->arm_joint) w->arm_joint->SetMaxFrictionTorque(float(nm)); }

// The toggler's + is its front sweeping up: about the robot's x (robot-body.txt)
bool hasToggler() { return w->toggler_joint != nullptr; }
double togglerAngleDeg() { return w->toggler_turned * 180 / PI; }
double togglerRateDps() {
  if (!w->toggler_joint) return 0;
  BodyInterface& bi = w->physics.GetBodyInterface();
  Vec3 rel = bi.GetAngularVelocity(w->things[w->toggler].id) - bi.GetAngularVelocity(w->things[w->chassis].id);
  return rel.Dot(chassisRotation() * Vec3::sAxisX()) * 180 / PI;
}
void addTogglerTorque(double nm) {
  if (!w->toggler_joint) return;
  Vec3 t = chassisRotation() * Vec3(float(nm), 0, 0);
  BodyInterface& bi = w->physics.GetBodyInterface();
  bi.AddTorque(w->things[w->toggler].id, t);
  bi.AddTorque(w->things[w->chassis].id, -t);
}
void setTogglerFriction(double nm) { if (w->toggler_joint) w->toggler_joint->SetMaxFrictionTorque(float(nm)); }

std::vector<std::pair<std::string, std::string>> toggleStates() {
  std::vector<std::pair<std::string, std::string>> out;
  for (const ToggleInfo& t : w->toggles) out.push_back({t.wall, t.set});
  return out;
}

void setClawTilt(double degrees) { w->claw_tilt = degrees; }

// A pin's or cup's middle and long axis, in the field (inches)
void pieceLine(int t, Vec& middle, Vec& axis) {
  if (w->things[t].kind == K_PIN) {
    Vec bottom;
    pinLine(t, bottom, axis);
    middle = {bottom.x + axis.x * w->pin_length / 2, bottom.y + axis.y * w->pin_length / 2, bottom.z + axis.z * w->pin_length / 2};
    return;
  }
  RVec3 p;
  Quat r;
  w->physics.GetBodyInterface().GetPositionAndRotation(w->things[t].id, p, r);
  middle = fromV(Vec3(p));
  axis = fromV(r * Vec3::sAxisZ()) ;
  double n = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
  axis = {axis.x / n, axis.y / n, axis.z / n};
}

bool inStack(int t) {
  for (const GoalInfo& g : w->goals)
    if (std::find(g.stack.begin(), g.stack.end(), t) != g.stack.end()) return true;
  return false;
}

// The cup a pin's bottom is nested in (a pin-and-cup combo standing on the field), or -1
int cupUnder(int pin) {
  Vec pm, pa;
  pieceLine(pin, pm, pa);
  for (size_t t = 0; t < w->things.size(); t++) {
    if (w->things[t].kind != K_CUP || inStack((int)t)) continue;
    Vec cm, ca;
    pieceLine((int)t, cm, ca);
    double up = pm.z - cm.z;
    if (std::fabs(ca.z) > 0.9 && std::hypot(pm.x - cm.x, pm.y - cm.y) < 0.6 && up > PIN_OVER_CUP - 0.5 && up < PIN_OVER_CUP + 0.5)
      return (int)t;
  }
  return -1;
}

// A pin let go (with its cup, if it's a combo): if its lowest piece is right over where it nests on a goal's stack -
// a pin into the goal or into the cup on top, a combo's cup onto the pin on top - it slides in and is Placed.  Says
// what happened, for the event log: where it was against the nearest stack when it missed
std::string seat(int pin) {
  int cup = w->nested.count(pin) ? w->nested[pin] : -1;
  int lowest = cup >= 0 ? cup : pin;
  Vec lm, la;
  pieceLine(lowest, lm, la);
  GoalInfo* best = nullptr;
  GoalInfo* nearest = nullptr;
  Vec target{}, nearest_target{};
  double nearest_side = 1e9;
  for (GoalInfo& g : w->goals) {
    Vec t{g.x, g.y, g.top + PIN_IN_GOAL};
    if (!g.stack.empty()) {
      Vec tm, ta;
      pieceLine(g.stack.back(), tm, ta);
      t = {tm.x, tm.y, tm.z + PIN_OVER_CUP};
    }
    // On a pin goes a cup (a combo's); into a goal or a cup goes a bare pin
    bool top_is_pin = !g.stack.empty() && w->things[g.stack.back()].kind == K_PIN;
    double side = std::hypot(lm.x - t.x, lm.y - t.y);
    if (side < nearest_side) { nearest_side = side; nearest = &g; nearest_target = t; }
    if (top_is_pin != (cup >= 0)) continue;
    double above = lm.z - t.z;
    if (std::fabs(la.z) > 0.95 && side < SEAT_SIDEWAYS && above > -SEAT_BELOW && above < SEAT_ABOVE) {
      best = &g;
      target = t;
    }
  }
  if (!best) {
    if (!nearest || nearest_side > 12) return "";
    char text[200];
    std::snprintf(text, sizeof(text), ": missed %s's %s by %.1f in (x %+.1f, y %+.1f), %.1f in over where it nests%s",
                  nearest->name.c_str(), nearest->stack.empty() ? "goal" : "stack", nearest_side, lm.x - nearest_target.x,
                  lm.y - nearest_target.y, lm.z - nearest_target.z, std::fabs(la.z) > 0.95 ? "" : ", tipped over");
    return text;
  }
  // Straight up, centered where it nests (and its pin on it), welded on
  BodyInterface& bi = w->physics.GetBodyInterface();
  auto place = [&](int t, Vec middle) {
    Vec m, a;
    pieceLine(t, m, a);
    Quat r = bi.GetRotation(w->things[t].id);
    Quat fix = Quat::sFromTo(toV(a).Normalized(), Vec3(0, 0, a.z >= 0 ? 1.0f : -1.0f));
    RVec3 origin = bi.GetPosition(w->things[t].id);
    Vec3 offset = fix * Vec3(origin - RVec3(toV(m)));  // origin from the middle, turned upright
    bi.SetPositionAndRotation(w->things[t].id, RVec3(toV(middle)) + offset, (fix * r).Normalized(), EActivation::Activate);
    bi.SetLinearAndAngularVelocity(w->things[t].id, Vec3::sZero(), Vec3::sZero());
  };
  place(lowest, target);
  if (cup >= 0) place(pin, {target.x, target.y, target.z + PIN_OVER_CUP});
  join(lowest, best->stack.empty() ? best->body : best->stack.back());
  best->stack.push_back(lowest);
  if (cup >= 0) best->stack.push_back(pin);
  int level = 0;
  for (int t : best->stack) level += w->things[t].kind == K_PIN;
  return std::string(cup >= 0 ? " and its cup" : "") + ": placed on " + best->name + ", level " + std::to_string(level);
}

// The jaws shut on whatever pin is between them: its middle line through the grip box (claw frame = the robot frame
// at the CAD's pose). Closing, they pull it to the middle of the grip box - the same hold every time
bool tryGrip() {
  BodyInterface& bi = w->physics.GetBodyInterface();
  RVec3 cp;
  Quat cr;
  bi.GetPositionAndRotation(w->things[w->claw].id, cp, cr);
  Quat inverse = cr.Conjugated();
  int best = -1;
  double side = 0, depth = 0;
  for (size_t t = 0; t < w->things.size() && best < 0; t++) {
    if (w->things[t].kind != K_PIN) continue;
    Vec bottom, axis;
    pinLine((int)t, bottom, axis);
    if (inStack((int)t)) continue;  // Placed - not the claw's to take
    for (double s = 0.5; s <= w->pin_length - 0.5; s += 0.5) {
      Vec3 point(float((bottom.x + axis.x * s) * IN), float((bottom.y + axis.y * s) * IN), float((bottom.z + axis.z * s) * IN));
      Vec q = fromV(inverse * Vec3(point - cp));
      const double* b = w->grip_box;
      if (q.x >= b[0] && q.x <= b[1] && q.y >= b[2] && q.y <= b[3] && q.z >= b[4] && q.z <= b[5]) {
        best = (int)t;
        side = q.x - (b[0] + b[1]) / 2;
        depth = q.y - (b[2] + b[3]) / 2;
        break;
      }
    }
  }
  if (best < 0) return false;
  takenFromLoader(best);
  // A pin standing in a cup comes up with it: the combo
  if (!w->nested.count(best)) {
    int cup = cupUnder(best);
    if (cup >= 0) {
      w->nested[best] = cup;
      join(best, cup);
    }
  }
  int cup = w->nested.count(best) ? w->nested[best] : -1;
  // The jaws pull it to their middle - as far as nothing fixed holds it back; past that they pull the robot over to it
  // instead (its tires slide). A combo still in a loader's chute is held by the chute's walls (0.1 in of room): moved
  // the whole way it went into the chute's mesh, came out the far side, and the weld to the claw flung the robot.  Held
  // off the middle of the jaws instead, it caught on the robot's own frame as the lift went up, with the same result
  std::vector<int> pieces = {best}, robot;
  if (cup >= 0) pieces.push_back(cup);
  for (size_t t = 0; t < w->things.size(); t++)
    if (robotKind(w->things[t].kind) && w->things[t].simulated) robot.push_back((int)t);
  AllBut others;  // Not the robot or what it's taking against each other
  for (int t : pieces) others.skip.push_back(w->things[t].id);
  for (int t : robot) others.skip.push_back(w->things[t].id);
  // How deep the bodies would be into what they can't pass through, moved by `move`
  auto deepestIn = [&](const std::vector<int>& bodies, const ObjectLayerFilter& layers, Vec3 move) {
    double deepest = 0;
    for (int t : bodies) {
      BodyLockRead lock(w->physics.GetBodyLockInterface(), w->things[t].id);
      const Body& body = lock.GetBody();
      CollideShapeSettings settings;
      settings.mBackFaceMode = EBackFaceMode::CollideWithBackFaces;
      ClosestHitCollisionCollector<CollideShapeCollector> hit;
      RMat44 where = body.GetCenterOfMassTransform().PostTranslated(move);
      w->physics.GetNarrowPhaseQueryNoLock().CollideShape(body.GetShape(), Vec3::sReplicate(1), where, settings, RVec3::sZero(), hit, {}, layers,
                                                          others);
      if (hit.HadHit()) deepest = std::max(deepest, double(hit.mHit.mPenetrationDepth));
    }
    return deepest;
  };
  // The largest part (1, 1/2, 1/4... or none) of `move` that takes them no deeper in than they are (half a mm)
  auto freePart = [&](const std::vector<int>& bodies, const ObjectLayerFilter& layers, Vec3 move) {
    double already = deepestIn(bodies, layers, Vec3::sZero());
    for (float part = 1; part > 0.01f; part *= 0.5f)
      if (deepestIn(bodies, layers, move * part) <= already + 0.0005) return part;
    return 0.0f;
  };
  PieceBlockers piece_blockers;
  RobotBlockers robot_blockers;
  Vec3 shift = cr * Vec3(float(side * IN), float(depth * IN), 0);
  float part = freePart(pieces, piece_blockers, -shift);
  for (int t : pieces) bi.SetPosition(w->things[t].id, bi.GetPosition(w->things[t].id) - shift * part, EActivation::Activate);
  Vec3 rest = shift * (1 - part);
  if (part < 1) {
    // What the piece can't make up the robot does, as far as it's free to move
    Vec3 robot_move = rest * freePart(robot, robot_blockers, rest);
    for (int t : robot) bi.SetPosition(w->things[t].id, bi.GetPosition(w->things[t].id) + robot_move, EActivation::Activate);
  }
  w->held_cup = cup;
  FixedConstraintSettings s;
  s.mAutoDetectPoint = true;
  s.mSpace = EConstraintSpace::WorldSpace;
  s.mNumVelocityStepsOverride = WELD_VELOCITY_STEPS;
  s.mNumPositionStepsOverride = WELD_POSITION_STEPS;
  w->grip = static_cast<FixedConstraint*>(bi.CreateConstraint(&s, w->things[w->claw].id, w->things[best].id));
  w->physics.AddConstraint(w->grip);
  w->held = best;
  w->closing_until = 0;
  event(w->now, "claw grabbed " + w->things[best].name + (cup >= 0 ? " with " + w->things[cup].name : ""));
  return true;
}

// The piston takes JAW_CLOSE_S to shut the jaws: a pin that gets between them by then (the drive keeps pushing in) is
// held
const double JAW_CLOSE_S = 0.12;

void setClawClosed(bool closed, double slow) {
  if (closed == w->claw_open) event(w->now, closed ? "claw closed" : "claw open");
  w->claw_open = !closed;
  if (!closed) {
    w->closing_until = 0;
    if (w->grip) {
      w->physics.RemoveConstraint(w->grip);
      w->grip = nullptr;
      event(w->now, "claw let go of " + w->things[w->held].name + seat(w->held));
      w->held = -1;
      w->held_cup = -1;
    }
    return;
  }
  if (w->grip || w->claw < 0) return;
  w->closing_until = w->now + JAW_CLOSE_S * slow;
  tryGrip();
}

// While the jaws are shutting
void clawStep() {
  if (w->closing_until <= 0 || w->grip) return;
  if (tryGrip()) return;
  if (w->now >= w->closing_until) {
    w->closing_until = 0;
    event(w->now, "claw closed on nothing");
  }
}

// What a distance sensor's light reflects off: everything real - the field, pieces, and the robot's own parts in front
// of it (the claw, the lift, a held piece) - but not the robot's solid stand-ins for the field pieces
class SensorSees final : public ObjectLayerFilter {
 public:
  bool ShouldCollide(ObjectLayer layer) const override { return layer != L_SOLID; }
};

// A V5 Distance Sensor's reading: the nearest thing in its cone, not along one line. FORUM (jpearman, VEX): "FOV is 24
// degrees (+/- 12) for long distances ... at shorter distances ... approximately +/- 18 degrees. switch over is at ~8
// inches". Cast as 25 rays (the middle, rings at 6, 12 and 18 degrees); the reading is the nearest distance at least
// two of them hit (a thing caught by one ray at the cone's edge returns too little light to count - ESTIMATE), or the
// nearest any hits. A surface the light only grazes (over 72 degrees off square-on, like the floor ahead of a sensor
// mounted level) sends too little back to count either (ESTIMATE). The part the sensor's mounted on doesn't block it;
// rays don't hit a part they start inside
double beamIn(RVec3 origin, Vec3 dir, double max_in, int mount) {
  Vec3 side = dir.GetNormalizedPerpendicular(), up = dir.Cross(side);
  struct Hit { double in, deg; };
  std::vector<Hit> hits;
  AllBut skip;
  if (mount >= 0) skip.skip.push_back(w->things[mount].id);
  SensorSees layers;
  RayCastSettings settings;
  settings.mTreatConvexAsSolid = false;
  auto cast = [&](double deg, double around) {
    double a = deg * PI / 180;
    Vec3 d = (dir * float(std::cos(a)) + (side * float(std::cos(around)) + up * float(std::sin(around))) * float(std::sin(a))).Normalized();
    RRayCast ray{origin, d * float(max_in * IN)};
    ClosestHitCollisionCollector<CastRayCollector> hit;
    w->physics.GetNarrowPhaseQuery().CastRay(ray, settings, hit, {}, layers, skip);
    if (!hit.HadHit()) return;
    RVec3 point = ray.GetPointOnRay(hit.mHit.mFraction);
    BodyLockRead lock(w->physics.GetBodyLockInterface(), hit.mHit.mBodyID);
    if (lock.Succeeded() && std::fabs(lock.GetBody().GetWorldSpaceSurfaceNormal(hit.mHit.mSubShapeID2, point).Dot(d)) < 0.3f) return;
    hits.push_back({hit.mHit.mFraction * max_in, deg});
  };
  cast(0, 0);
  const std::pair<double, int> rings[] = {{6, 6}, {12, 8}, {18, 10}};
  for (auto& ring : rings)
    for (int k = 0; k < ring.second; k++) cast(ring.first, 2 * PI * (k + 0.5 * (ring.first == 12)) / ring.second);
  // The wide cone only up close
  std::vector<double> seen;
  for (const Hit& h : hits)
    if (h.deg <= 12.01 || h.in < 8) seen.push_back(h.in);
  if (seen.empty()) return max_in;
  std::sort(seen.begin(), seen.end());
  for (size_t i = 0; i + 1 < seen.size(); i++)
    if (seen[i + 1] - seen[i] <= 0.5 + 0.03 * seen[i]) return seen[i];
  return seen[0];
}

double clawRangeIn(double max_in) {
  if (w->claw < 0) return max_in;
  RVec3 cp;
  Quat cr;
  w->physics.GetBodyInterface().GetPositionAndRotation(w->things[w->claw].id, cp, cr);
  const double* d = w->body.claw.sensor_dir;
  return beamIn(cp + cr * toV(w->claw_sensor), cr * Vec3(float(d[0]), float(d[1]), float(d[2])).Normalized(), max_in, w->claw);
}

double rayFromRobot(Vec robot_point, double angle_deg, double max_in) {
  double a = angle_deg * PI / 180;
  Vec3 dir = chassisRotation() * Vec3(float(std::sin(a)), float(std::cos(a)), 0);
  return beamIn(robotToWorld(robot_point), dir, max_in, w->chassis);
}

std::string livePoses() {
  std::string out;
  for (size_t i = 0; i < w->things.size(); i++) {
    const Thing& thing = w->things[i];
    if (thing.is_static || !thing.record) continue;
    double p[7];
    bodyPose((int)i, p);
    out += (out.empty() ? "[" : ",[") + std::to_string(i);
    for (int k = 0; k < 7; k++) out += "," + fmt(p[k], k < 3 ? 3 : 4);
    out += "]";
  }
  return out;
}

std::string liveEvents() {
  static size_t sent = 0;
  static bool first = true;
  std::string out;
  if (first && w->claw >= 0) out = w->claw_open ? "\"claw open\"" : "\"claw closed\"";  // how the claw starts, like a replay
  first = false;
  for (; sent < w->events.size(); sent++) out += (out.empty() ? "\"" : ",\"") + escape(w->events[sent].second) + "\"";
  return out;
}

void recordFrame(double t) {
  if (w->frames.empty()) {
    w->time_offset = w->now - t;  // Events are stamped on the physics clock
    if (w->claw >= 0) event(w->now, w->claw_open ? "claw open" : "claw closed");
  }
  std::string frame = "[" + fmt(t, 3);
  for (size_t i = 0; i < w->things.size(); i++) {
    Thing& thing = w->things[i];
    if (thing.is_static || !thing.record) continue;
    double p[7];
    bodyPose((int)i, p);
    bool moved = !thing.recorded_once;
    for (int k = 0; k < 3 && !moved; k++) moved = std::fabs(p[k] - thing.last[k]) > 0.005;
    for (int k = 3; k < 7 && !moved; k++) moved = std::fabs(p[k] - thing.last[k]) > 0.0005;
    if (!moved) continue;
    if (!thing.recorded_once) for (int k = 0; k < 7; k++) thing.pose0[k] = p[k];
    thing.recorded_once = true;
    std::copy(p, p + 7, thing.last);
    frame += ",[" + std::to_string(i);
    for (int k = 0; k < 7; k++) frame += "," + fmt(p[k], k < 3 ? 3 : 4);
    frame += "]";
  }
  frame += "]";
  w->frames.push_back(frame);
}

void event(double t, const std::string& text) { w->events.push_back({t, text}); }

std::string scoreSummary() {
  int pins = 0, cups = 0;
  std::string where = placedSummary(&pins, &cups);
  std::string toggles;
  for (const ToggleInfo& t : w->toggles) toggles += (toggles.empty() ? "; toggles " : ", ") + t.wall + " " + (t.set.empty() ? "not set" : t.set);
  if (pins + cups == 0) return "nothing placed" + toggles;
  return std::to_string(pins) + " pins and " + std::to_string(cups) + " cups placed (" + where + ")" + toggles;
}

std::string json(const std::string& glb_base64) {
  std::string out;
  out.reserve(1 << 20);
  out += "{\"meshes\":{";
  bool first = true;
  for (auto& entry : w->meshes) {
    if (!first) out += ",";
    first = false;
    out += "\"" + entry.first + "\":{\"positions\":[";
    for (size_t i = 0; i < entry.second.positions.size(); i++) out += (i ? "," : "") + fmt(entry.second.positions[i], 3);
    out += "],\"indices\":[";
    for (size_t i = 0; i < entry.second.indices.size(); i++) out += (i ? "," : "") + std::to_string(entry.second.indices[i]);
    out += "]}";
  }
  out += "},\"bodies\":[";
  for (size_t i = 0; i < w->things.size(); i++) {
    const Thing& t = w->things[i];
    double p[7];
    if (t.is_static) std::copy(t.pose0, t.pose0 + 7, p);
    else std::copy(t.pose0, t.pose0 + 7, p);
    out += i ? "," : "";
    out += "{\"id\":" + std::to_string(i) + ",\"name\":\"" + escape(t.name) + "\",\"kind\":\"" + kindName(t.kind) +
           "\",\"static\":" + (t.is_static ? "true" : "false") + ",\"pose\":[";
    for (int k = 0; k < 7; k++) out += (k ? "," : "") + fmt(p[k], k < 3 ? 3 : 4);
    out += "],\"parts\":[";
    for (size_t k = 0; k < t.parts.size(); k++)
      out += std::string(k ? "," : "") + "{\"mesh\":\"" + t.parts[k].mesh + "\",\"color\":\"" + t.parts[k].color +
             "\",\"opacity\":" + fmt(t.parts[k].opacity, 2) + ",\"pos\":[0,0,0],\"quat\":[" + fmt(t.parts[k].quat[0], 5) + "," +
             fmt(t.parts[k].quat[1], 5) + "," + fmt(t.parts[k].quat[2], 5) + "," + fmt(t.parts[k].quat[3], 5) + "]}";
    out += "]}";
  }
  out += "],\"frames\":[";
  for (size_t i = 0; i < w->frames.size(); i++) out += (i ? "," : "") + w->frames[i];
  out += "],\"robotId\":" + std::to_string(w->chassis);
  out += ",\"events\":[";
  for (size_t i = 0; i < w->events.size(); i++)
    out += (i ? "," : "") + std::string("[") + fmt(w->events[i].first - w->time_offset, 3) + ",\"" + escape(w->events[i].second) + "\"]";
  out += "]";
  if (w->has_cad && !glb_base64.empty()) {
    out += ",\"robotModel\":{\"glb\":\"" + glb_base64 + "\",\"cadToRobot\":[";
    for (int k = 0; k < 16; k++) out += (k ? "," : "") + fmt(w->cad_to_robot[k], 6);
    out += "],\"nodeBody\":{";
    std::vector<std::pair<std::string, int>> map;
    for (auto& entry : w->body.cad_nodes) {
      int t = entry.first == "chassis" ? w->chassis : entry.first == "carriage" ? w->carriage : entry.first == "arm" ? w->arm
            : entry.first == "claw" ? w->claw : entry.first == "mid" ? w->mid : entry.first == "toggler" ? w->toggler : -1;
      if (t >= 0) map.push_back({entry.second, t});
    }
    map.insert(map.end(), w->wheel_nodes.begin(), w->wheel_nodes.end());
    for (size_t k = 0; k < map.size(); k++) out += (k ? "," : "") + std::string("\"") + escape(map[k].first) + "\":" + std::to_string(map[k].second);
    out += "},\"hide\":[";
    for (size_t k = 0; k < w->body.cad_hide.size(); k++) out += (k ? "," : "") + std::string("\"") + escape(w->body.cad_hide[k]) + "\"";
    out += "],\"flapExtendIn\":" + fmt(w->body.toggler.flap_extend_in, 3) + "}";
  }
  out += "}";
  return out;
}

}  // namespace p3
}  // namespace rwsim

/*
 * This file is part of the mod-playerbots module for AzerothCore. See AUTHORS file for Copyright
 * information; released under GNU GPL v2 license, redistribute/modify under version 2 of the License,
 * or (at your option) any later version.
 */

#ifndef ACORE_JUMPARC_H
#define ACORE_JUMPARC_H

#include <optional>
#include <vector>

#include "Define.h"

// Client airborne physics for bots: sweeps a jump, knockback or fall through the world and splits it into spline
// segments. No core types, so it is unit-testable without a server; the world is reached through CollisionProbe.
namespace Acore::JumpArc
{
// Client values; the core's Movement::gravity and terminal velocities match them.
constexpr float GRAVITY = 19.29110527f;
constexpr float JUMP_VELOCITY = 7.9555473f;
constexpr float TERMINAL_VELOCITY = 60.148003f;
constexpr float SAFE_FALL_TERMINAL_VELOCITY = 7.0f;

constexpr float NO_HEIGHT = -100000.0f;  // the core's INVALID_HEIGHT

constexpr uint32 STEP_MS = 50;          // chord length while the descent still accelerates
constexpr uint32 CAPPED_STEP_MS = 500;  // at terminal velocity the path is straight, so a long chord is exact
constexpr uint32 MAX_STEPS = 200;
constexpr float FLOOR_SEARCH_MARGIN = 1.0f;
constexpr float TAKEOFF_SNAP = 0.5f;  // a floor this far above the takeoff point is where the bot stands
constexpr float WALK_STEP = 0.5f;     // floor probe spacing on a walk toward an edge
constexpr float SWIM_DEPTH = 0.75f;   // share of collision height; shallower water is stood in, as the core decides
// A void fall ends at least this far below the map's lowest point: the core counts only a body strictly below it as out
// of bounds.
constexpr float VOID_DEPTH = 1.0f;
// The client's body starts this many collision radii above the feet: a ledge lower than that is landed on, a taller one
// is a wall.
constexpr float STEP_HEIGHT_PER_RADIUS = 1.849399f;
constexpr float DEFAULT_COLLISION_RADIUS = 0.33333334f;

struct Point
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

enum class SegmentKind : uint8
{
    Parabolic,  // exact-gravity arc: the spline's parabola with amplitude ParabolicAmplitude(durationMs)
    Linear      // terminal velocity reached: a straight line
};

struct Segment
{
    Point start;
    Point end;
    uint32 durationMs = 0;
    float startVz = 0.0f;  // up positive
    SegmentKind kind = SegmentKind::Parabolic;
};

enum class Outcome : uint8
{
    Landed,
    Liquid,   // landed on a liquid surface, which takes no fall damage
    Void,     // fell below the map's lowest point, which kills
    DropCap,  // fell below Launch::minZ
    StepCap   // still airborne after MAX_STEPS chords
};

enum class Contact : uint8
{
    None,
    Wall,
    Ceiling
};

struct Launch
{
    Point position;
    Point velocity;  // z up positive
    float terminalVelocity = TERMINAL_VELOCITY;
    float collisionHeight = 2.03f;
    float landingOffset = 0.0f;  // hover height
    float minZ = NO_HEIGHT;      // refuse a trajectory that drops below this
    float stepHeight = DEFAULT_COLLISION_RADIUS * STEP_HEIGHT_PER_RADIUS;
    bool waterWalking = false;   // liquid surfaces are floors, and landing on one deals fall damage
    bool stopAtContact = false;  // a wall or a ceiling ends the sweep, as StepCap with its contact
};

class CollisionProbe
{
public:
    virtual ~CollisionProbe() = default;

    // First hit of static or dynamic geometry from `from` toward `to`, pulled back a little toward `from`.
    virtual bool RayHit(Point const& from, Point const& to, Point& hit) const = 0;
    // Heightmap only, NO_HEIGHT where there is none.
    virtual float TerrainZ(float x, float y) const = 0;
    // Highest floor (terrain, models, gameobjects) at or below zFrom within maxSearch, NO_HEIGHT when none.
    virtual float FloorZ(float x, float y, float zFrom, float maxSearch) const = 0;
    // The liquid surface when the point is in liquid, NO_HEIGHT otherwise.
    virtual float LiquidZ(float x, float y, float z) const = 0;
    // The map's lowest point; a fall below it is a fall into the void.
    virtual float MinZ(float x, float y) const = 0;
};

struct Trajectory
{
    Outcome outcome = Outcome::StepCap;
    std::vector<Segment> segments;  // empty when the bot lands where it is
    Point takeoff;                  // where the bot leaves the ground
    Point landing;
    // The first wall or ceiling met before the landing: the flight goes on, down the wall or under the ceiling.
    Contact contact = Contact::None;

    bool Landed() const { return outcome == Outcome::Landed || outcome == Outcome::Liquid; }
    // Lands, or falls into the void: either way the fall plays out.
    bool Ends() const { return Landed() || outcome == Outcome::Void; }
};

Trajectory Sweep(Launch const& launch, CollisionProbe const& probe);
// Walks at the launch's horizontal speed until the floor drops away, then falls from there, as a client walking off a
// ledge does. StepCap when a wall (its contact) or maxWalk comes first.
Trajectory WalkOff(Launch const& launch, CollisionProbe const& probe, float maxWalk);

// The parabolic amplitude that makes the spline's vertical acceleration exactly GRAVITY over the duration.
float ParabolicAmplitude(uint32 durationMs);
// The spline velocity that makes its duration equal the segment's.
float SegmentVelocity(Segment const& segment);
// Where the segment's spline puts the bot `elapsedMs` in, and its vertical speed there.
Point PositionAt(Segment const& segment, uint32 elapsedMs);
float VerticalSpeedAt(Segment const& segment, uint32 elapsedMs);
// The rest of a segment after `elapsedMs`, which follows the same path when launched from where the bot is.
Segment Remainder(Segment const& segment, uint32 elapsedMs);

// The fall damage of Player::HandleFall, per yard of fall from the flight's highest point.
constexpr float FALL_DMG_EQU_SLOPE = 0.018f;
constexpr float FALL_DMG_EQU_INTERCEPT = -0.2426f;
// Minimum fall distance that deals damage: the equation resolves to 0 damage there, without safe fall.
constexpr float MIN_FALL_DMG_DIST = 13.48f;

// The share of the maximum health a fall costs, before the server's rate; `safeFall` in yards off the fall.
float FallDamageShare(float fall, int32 safeFall = 0);
// The highest point of the flight, inside a segment too: what the fall counts from. The walk to an edge is not
// part of it.
float HighestPoint(Trajectory const& arc);

// Closed numbers of a flight that leaves the ground at `upSpeed` (yd/s; 0: runs off), with nothing in its way. `rise`
// is the landing's height above the take-off (below: negative).
float ApexHeight(float upSpeed);
// Seconds in the air; none when the arc never gets that high.
std::optional<float> AirTime(float rise, float upSpeed);
// Whether a body moving at `speed` over the ground gets `distance` yards far before it comes down to `rise`.
bool Reaches(float distance, float rise, float speed, float upSpeed);

enum class Crossing : uint8
{
    Walk,     // as today: walked, or a bank climbed out of the water
    Jump,
    RunOff,
    TooSlow,  // an arc makes it, but not at the unit's speed: it waits at the take-off
    NoArc     // no jump gets that high
};

struct CrossingRules
{
    float walkRise = 1.07f;  // a walking step, up or down
    float walkGap = 2.0f;    // ends this close on the map are walked
    float jumpUpSpeed = JUMP_VELOCITY;
    float runOffUpSpeed = 0.0f;
    bool water = true;  // water is a landing to run off into, and a bank is climbed out of it
};

struct CrossingPlan
{
    Crossing how = Crossing::Walk;
    float speed = 0.0f;    // over the ground at take-off; for TooSlow the speed it would take
    float airTime = 0.0f;  // seconds; 0 for a walk
};

// How the two ends of a connection are crossed: `distance` on the map and `rise` from take-off to landing, by a unit
// that moves at `unitSpeed`. A flight is never faster than that. It does not look at the world: walls, rails and
// ceilings are the sweep's.
CrossingPlan HowToCross(float distance, float rise, float unitSpeed, bool fromWater = false, bool intoWater = false,
                        CrossingRules const& rules = {});
}  // namespace Acore::JumpArc

#endif

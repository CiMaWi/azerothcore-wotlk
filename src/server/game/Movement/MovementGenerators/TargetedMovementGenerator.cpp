/*
 * This file is part of the AzerothCore Project. See AUTHORS file for Copyright information
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#include "TargetedMovementGenerator.h"
#include "ChaseDestination.h"
#include "Creature.h"
#include "CreatureAI.h"
#include "JumpProbe.h"
#include "MoveSpline.h"
#include "MoveSplineInit.h"
#include "NearMoveProbe.h"
#include "Pet.h"
#include "Player.h"
#include "RefusedMove.h"
#include "Spell.h"
#include "Transport.h"
#include "WaterWay.h"

static bool IsMutualChase(Unit* owner, Unit* target)
{
    if (target->GetMotionMaster()->GetCurrentMovementGeneratorType() != CHASE_MOTION_TYPE)
        return false;

    return target->GetVictim() == owner;
}

inline float GetChaseRange(Unit const* owner, Unit const* target)
{
    float hitboxSum = owner->GetCombatReach() + target->GetCombatReach();

    float hoverDelta = owner->GetHoverHeight() - target->GetHoverHeight();
    if (hoverDelta != 0.0f)
        return std::sqrt(std::max(hitboxSum * hitboxSum - hoverDelta * hoverDelta, 0.0f));

    return hitboxSum;
}

template<class T>
bool ChaseMovementGenerator<T>::PositionOkay(T* owner, Unit* target, Optional<float> maxDistance, Optional<ChaseAngle> angle)
{
    float const distSq = owner->GetExactDistSq(target);

    // Distance between owner(chaser) and target is greater than the allowed distance.
    if (maxDistance && distSq > G3D::square(*maxDistance))
        return false;

    // owner's relative angle to its target is not within boundaries
    if (angle && !angle->IsAngleOkay(target->GetRelativeAngle(owner)))
        return false;

    // owner cannot see its target
    if (!owner->IsWithinLOSInMap(target))
        return false;
    return true;
}

static Acore::WaterWay::RefusedWay::Place PlaceOf(Unit const* unit)
{
    return {unit->GetPositionX(), unit->GetPositionY(), unit->GetPositionZ()};
}

// Whether the owner can fight its target from where it stands: within the chase's range and in sight
template<class T>
bool ChaseMovementGenerator<T>::Reaches(T* owner) const
{
    Unit const* target = GetTarget();
    // melee range already includes hitboxes
    float const reach = _range ? _range->MaxRange + GetChaseRange(owner, target) : owner->GetMeleeRange(target);
    return Acore::Chase::InReach(owner->GetExactDist(target), reach, owner->IsWithinLOSInMap(target));
}

// The one place that marks the target "cannot reach": a target in reach and in sight never is, whatever way failed,
// and loses a mark it has. Returns whether it is marked now
template<class T>
bool ChaseMovementGenerator<T>::MarkUnreached(T* owner)
{
    Creature* cOwner = owner->ToCreature();
    if (!cOwner)
        return false;

    if (Reaches(owner))
    {
        cOwner->SetCannotReachTarget();
        return false;
    }

    cOwner->SetCannotReachTarget(GetTarget()->GetGUID());
    return true;
}

template<class T>
void ChaseMovementGenerator<T>::SetOffsetAndAngle(std::optional<ChaseRange> dist, std::optional<ChaseAngle> angle)
{
    _range = dist;
    _angle = angle;
    _fallbackPositioning = false;
    _lastTargetPosition.reset();
}

template<class T>
void ChaseMovementGenerator<T>::SetNewTarget(Unit* target)
{
    // the same target ordered again is the same question
    if (target != GetTarget())
        _waterRefusal.Clear();

    SetTarget(target);
    _fallbackPositioning = false;
    _toldBound = false;
    _rangeRefusal.Clear();
    _lastTargetPosition.reset();
}

template<class T>
void ChaseMovementGenerator<T>::DistanceYourself(T* owner, float distance)
{
    // make a new path if we have to...
    if (!i_path)
        i_path = std::make_unique<PathGenerator>(owner);

    float x, y, z;
    GetTarget()->GetNearPoint(owner, x, y, z, owner->GetBoundaryRadius(), distance, GetTarget()->GetAngle(owner));
    if (DispatchSplineToPosition(owner, x, y, z, false, false, 0.f, false, false))
    {
        m_currentMode = CHASE_MODE_DISTANCING;
        if constexpr (!std::is_same_v<T, Player>)
        {
            owner->AI()->DistancingStarted();
        }
    }
}

// Whether the owner's finished spline was a way ordered in part (WayCrossing::Order) that ended short of its end: the
// rest is searched from here, whether or not the target has moved
static bool EndedShort(Unit const* owner, PathGenerator const* path)
{
    return path && path->IsCornerSearch() && !(path->GetPathType() & PATHFIND_NOPATH) && !path->GetPath().empty() &&
        (owner->movespline->FinalDestination() - path->GetPath().back()).squaredLength() > 1.0f;
}

// No way leads to the target
template<class T>
void ChaseMovementGenerator<T>::GiveUpWay(T* owner, bool refused)
{
    if (!MarkUnreached(owner))
        return;

    Creature* cOwner = owner->ToCreature();
    bool const controlled = cOwner->IsPet() || cOwner->IsControlledByPlayer();

    // A victim over the range is not reached within the engine's 10 s: the evade comes at the creature's next update
    // (this generator still runs here). In an instance the timer stands; a pet goes back by its AI
    if (refused && !owner->GetMap()->Instanceable() && !controlled)
        cOwner->GetCombatManager().ExpireEvadeTimer();

    if (controlled)
        cOwner->AttackStop();
}

// A piece of the way to the spline: i_path's first, or the rest of the last way over a connection in a line
template<class T>
void ChaseMovementGenerator<T>::LaunchWay(T* owner, bool line)
{
    Movement::MoveSplineInit init(owner);
    if (line)
        _crossing.OrderLine(*owner, init);
    else
        _crossing.Order(*owner, init, *i_path);

    // Stands at a take-off too
    owner->AddUnitState(UNIT_STATE_CHASE_MOVE);
    if (_facesTarget)
        init.SetFacing(GetTarget());

    init.SetWalk(_walks);
    init.Launch();
}

template<class T>
bool ChaseMovementGenerator<T>::DispatchSplineToPosition(T* owner, float x, float y, float z, bool walk, bool cutPath, float maxTarget, bool forceDest, bool target)
{
    Creature* cOwner = owner->ToCreature();
    G3D::Vector3 const targetPos = GetTarget()->GetPosition();

    if (owner->IsHovering())
        owner->UpdateAllowedPositionZ(x, y, z);

    auto isPathUsable = [&]()
    {
        uint32 pathType = i_path->GetPathType();
        // a chase's path is never PATHFIND_INCOMPLETE: the corner search gives a way or none (pathing PA115d1)
        return !(pathType & PATHFIND_NOPATH);
    };

    // Every chase search takes the search bound (SearchBound.h, pathing PA158). A creature's first refusal at the range
    // ends its chase below; what is refused after that is a fault, told once per target (pathing-2 PB47a)
    bool const instance = owner->GetMap()->Instanceable();
    i_path->SetCaller(Acore::CornerPath::Caller::Chase, &_toldBound);
    i_path->SetRefusalIsAnswer(cOwner && _rangeRefusal.IsAnswer(instance));
    bool pathFailed = !i_path->CalculatePath(x, y, z, forceDest) || !isPathUsable();
    bool usedFallback = false;

    // Targets with an oversized combat reach can stand entirely over unwalkable space
    // (e.g. Kologarn) so pathing to their center or to an angled near point (pets chase
    // to behind the target, which may hang over the void) fails even though the melee
    // ring covers the navmesh. Retry against the nearest point on the ring, ignoring the
    // chase angle, via GetNearPoint2D: GetNearPoint's LoS repositioning must be avoided
    // here, it can rotate the point to the far side of the target.
    // A target over the bound's range is as far for every retry, and one that the water keeps off lies in the same
    // water: no retry then.
    bool const waterRefused = pathFailed && Acore::WaterWay::IsRefusal(i_path->GetCornerSearch().water);
    if (waterRefused)
        _waterRefusal.Note(PlaceOf(owner), PlaceOf(GetTarget()), getMSTime());

    if (pathFailed && !waterRefused && !i_path->GetCornerSearch().refused
        && (!_range || _range->MaxRange <= CONTACT_DISTANCE)
        && !GetTarget()->IsCharmedOwnedByPlayerOrPlayer() && GetTarget()->GetCombatReach() > NOMINAL_MELEE_RANGE)
    {
        GetTarget()->GetNearPoint2D(owner, x, y, 0.0f, GetTarget()->GetAngle(owner));
        z = targetPos.z;
        owner->UpdateAllowedPositionZ(x, y, z);
        if (std::abs(z - targetPos.z) < maxTarget)
        {
            pathFailed = !i_path->CalculatePath(x, y, z, forceDest) || !isPathUsable();
            // the destination already lies on the melee ring, nothing to cut
            cutPath = false;

            if (!pathFailed)
                usedFallback = true;
        }

        if (pathFailed)
        {
            // If the nearest point on the melee ring is also unpathable (e.g. Brain of Yogg-Saron
            // where the 30yd combat reach extends beyond the room's walls into geometry, but the
            // floor directly underneath the target is walkable), fall back to pathing directly
            // toward the target's ground position and cut the path once within combat range.
            float groundZ = targetPos.z;
            owner->UpdateAllowedPositionZ(targetPos.x, targetPos.y, groundZ);
            if (std::abs(groundZ - targetPos.z) < maxTarget)
            {
                x = targetPos.x;
                y = targetPos.y;
                z = groundZ;
                pathFailed = !i_path->CalculatePath(x, y, z, forceDest) || !isPathUsable();
                cutPath = true;
                if (!pathFailed)
                    usedFallback = true;
            }
        }
    }

    if (pathFailed)
    {
        _fallbackPositioning = false;
        if (cOwner)
        {
            bool const refused = i_path->GetCornerSearch().refused;
            if (refused)
                _rangeRefusal.Refuse();

            GiveUpWay(owner, refused);
        }

        owner->StopMoving();
        return false;
    }

    _fallbackPositioning = usedFallback;
    _rangeRefusal.Clear();

    if (cutPath)
        i_path->ShortenPathUntilDist(targetPos, maxTarget);

    if (cOwner)
    {
        cOwner->SetCannotReachTarget();
    }

    i_recalculateTravel = true;
    _facesTarget = target;
    _walks = walk;
    LaunchWay(owner, false);
    return true;
}

template<class T>
bool ChaseMovementGenerator<T>::DoUpdate(T* owner, uint32 time_diff)
{
    if (!GetTarget() || !GetTarget()->IsInWorld() || !owner->IsInMap(GetTarget()))
        return false;

    if (!owner || !owner->IsAlive())
        return false;

    if (owner->HasUnitState(UNIT_STATE_NO_COMBAT_MOVEMENT)) // script paused combat movement
    {
        owner->StopMoving();
        _lastTargetPosition.reset();
        return true;
    }

    Creature* cOwner = owner->ToCreature();
    bool isStoppedBecauseOfCasting = cOwner && cOwner->IsMovementPreventedByCasting();

    // the owner might be unable to move (rooted, without speed or casting), or we have lost the target, pause movement
    if (owner->HasUnitState(UNIT_STATE_NOT_MOVE) || RefusedMove::HasNoSpeed(*owner) || HasLostTarget(owner) ||
        isStoppedBecauseOfCasting)
    {
        // Every time a caster mob stops to cast a spell, the leash timer ticks down. Once the timer expires, the mob evades and walks home.
        owner->StopMoving();
        _lastTargetPosition.reset();

        if (cOwner)
            cOwner->SetCannotReachTarget();

        return true;
    }

    if (_crossing.IsOnLine(*owner))
        return true;

    bool forceDest =
        //(cOwner && (cOwner->isWorldBoss() || cOwner->IsDungeonBoss())) || // force for all bosses, even not in instances
        (GetTarget()->IsPlayer() && GetTarget()->ToPlayer()->IsGameMaster()) || // for .npc follow
        (owner->CanFly())
        ; // closes "bool forceDest", that way it is more appropriate, so we can comment out crap whenever we need to

    Unit* target = GetTarget();

    bool mutualChase = IsMutualChase(owner, target);
    bool const mutualTarget = target->GetVictim() == owner;
    float const chaseRange = GetChaseRange(owner, target);
    float const meleeRange = owner->GetMeleeRange(target);
    float const minTarget = (_range ? _range->MinTolerance : 0.0f) + chaseRange;
    float const maxTarget = _range ? _range->MaxTolerance + chaseRange : CONTACT_DISTANCE + chaseRange;

    Optional<ChaseAngle> angle = (mutualChase || _fallbackPositioning) ? Optional<ChaseAngle>() : _angle;

    // Prevent almost infinite spinning of mutual targets.
    if (angle && !mutualChase && _mutualChase && mutualTarget && chaseRange < meleeRange)
    {
        angle = Optional<ChaseAngle>();
        mutualChase = true;
    }

    // Prevent almost infinite spinning for pets with mutualTarget
    // _mutualChase is false for previous check
    if (angle && !mutualChase && !_mutualChase && mutualTarget && chaseRange < meleeRange && cOwner && cOwner->IsPet())
    {
        angle = Optional<ChaseAngle>();
        mutualChase = true;
    }

    // periodically check if we're already in the expected range...
    i_recheckDistance.Update(time_diff);
    bool const recheckDue = i_recheckDistance.Passed();
    if (recheckDue)
    {
        i_recheckDistance.Reset(400); // Sniffed value

        // a marked target that came into reach by itself: no way is ordered to it that would end the mark
        if (cOwner && cOwner->GetCannotReachTarget() && Reaches(owner))
            cOwner->SetCannotReachTarget();

        if (m_currentMode != CHASE_MODE_DISTANCING)
        {
            if (i_recalculateTravel && PositionOkay(owner, target, _movingTowards ? maxTarget : Optional<float>(), angle))
            {
                if ((owner->HasUnitState(UNIT_STATE_CHASE_MOVE) && !target->isMoving() && !mutualChase) || _range)
                {
                    i_recalculateTravel = false;
                    i_path = nullptr;
                    if (cOwner)
                        cOwner->SetCannotReachTarget();
                    owner->StopMoving();
                    owner->SetInFront(target);
                    MovementInform(owner);
                    return true;
                }
            }
        }
    }

    // At a take-off the way goes on; the target is watched meanwhile
    if (owner->HasUnitState(UNIT_STATE_CHASE_MOVE) && owner->movespline->Finalized())
    {
        switch (_crossing.Cross(*owner, time_diff))
        {
            case WayCrossing::Step::Fly:
                return true;
            case WayCrossing::Step::Line:
                LaunchWay(owner, true);
                return true;
            case WayCrossing::Step::End:
                // Short of the target: no arrival
                i_recalculateTravel = false;
                i_path = nullptr;
                owner->ClearUnitState(UNIT_STATE_CHASE_MOVE);
                GiveUpWay(owner, false);
                return true;
            case WayCrossing::Step::Moved:
                _lastTargetPosition.reset();
                break;
            case WayCrossing::Step::None:
            case WayCrossing::Step::Wait:
                break;
        }
    }

    // if we're done moving, we want to clean up
    if (owner->HasUnitState(UNIT_STATE_CHASE_MOVE) && owner->movespline->Finalized() && !_crossing.IsAtTakeoff())
    {
        if (EndedShort(owner, i_path.get()))
            _lastTargetPosition.reset();

        i_recalculateTravel = false;
        i_path = nullptr;
        owner->ClearUnitState(UNIT_STATE_CHASE_MOVE);
        owner->SetInFront(target);

        if (cOwner)
            cOwner->SetCannotReachTarget();

        MovementInform(owner);
    }

    if (cOwner)
    {
        if (i_recalculateTravel)
            i_leashExtensionTimer.Reset(cOwner->GetAttackTime(BASE_ATTACK));
    }

    if (m_currentMode == CHASE_MODE_DISTANCING)
    {
        if (owner->HasUnitState(UNIT_STATE_CHASE_MOVE))
            return true;

        // Stopped on its way (a cast, a stun, a script's pause, another generator): Unit::StopMoving took the state
        // that the end of the step is told by, so the step is over here. The AI is not told: DistancingEnded would
        // set the range from before the step over one the script has set meanwhile
        m_currentMode = CHASE_MODE_NORMAL;
        _lastTargetPosition.reset();
    }

    // a chase refused at the range asks again only after a pause, and so does one refused by the water
    _rangeRefusal.Update(time_diff);
    if (!_rangeRefusal.MayAsk() || _waterRefusal.Holds(PlaceOf(owner), PlaceOf(target), getMSTime()))
        return true;

    // if the target moved, we have to consider whether to adjust
    Acore::Chase::AskFacts facts;
    facts.NeverAsked = !_lastTargetPosition;
    facts.Moved = _lastTargetPosition && target->GetPosition() != _lastTargetPosition.value();
    facts.MutualChanged = mutualChase != _mutualChase;
    facts.RecheckDue = recheckDue;
    facts.Stands = !owner->HasUnitState(UNIT_STATE_CHASE_MOVE);
    // the sight line is asked only where it counts
    facts.Sees = !(facts.RecheckDue && facts.Stands) || owner->IsWithinLOSInMap(target);
    if (Acore::Chase::AsksAgain(facts))
    {
        _lastTargetPosition = target->GetPosition();
        _mutualChase = mutualChase;
        _fallbackPositioning = false;
        angle = mutualChase ? Optional<ChaseAngle>() : _angle;
        if (owner->HasUnitState(UNIT_STATE_CHASE_MOVE) || !PositionOkay(owner, target, maxTarget, angle))
        {
            // can we get to the target?
            if (cOwner && !target->isInAccessiblePlaceFor(cOwner))
            {
                MarkUnreached(owner);
                cOwner->StopMoving();
                i_path = nullptr;
                return true;
            }

            // figure out which way we want to move
            float x, y, z;
            target->GetPosition(x, y, z);
            bool moveToward = !Reaches(owner);

            // make a new path if we have to...
            if (!i_path || moveToward != _movingTowards)
                i_path = std::make_unique<PathGenerator>(owner);
            else
                i_path->Clear();

            // Predict chase destination to keep up with chase target
            float additionalRange = 0;
            bool predictDestination = !mutualChase && target->isMoving();
            if (predictDestination)
            {
                UnitMoveType moveType = MOVE_RUN;
                if (target->CanFly())
                    moveType = target->HasUnitMovementFlag(MOVEMENTFLAG_BACKWARD) ? MOVE_FLIGHT_BACK : MOVE_FLIGHT;
                else
                {
                    if (target->IsWalking())
                        moveType = MOVE_WALK;
                    else
                        moveType = target->HasUnitMovementFlag(MOVEMENTFLAG_BACKWARD) ? MOVE_RUN_BACK : MOVE_RUN;
                }
                float speed = target->GetSpeed(moveType) * 0.5f;
                additionalRange = owner->GetExactDistSq(target) < G3D::square(speed) ? 0 : speed;
            }

            bool shortenPath;

            // if we want to move toward the target and there's no fixed angle...
            if (moveToward && !angle)
            {
                // ...we'll pathfind to the center, then shorten the path
                shortenPath = true;
            }
            else
            {
                // otherwise, we fall back to nearpoint finding
                target->GetNearPoint(owner, x, y, z, (moveToward ? maxTarget : minTarget) - chaseRange - additionalRange, 0, angle ? target->ToAbsoluteAngle(angle->RelativeAngle) : target->GetAngle(owner));
                shortenPath = false;

                // a near point on another level than the victim's (over a drop) is not asked: the victim is, as above
                // (ChaseDestination.h, pathing PA159)
                if (!Acore::Chase::UsesNearPoint(z, target->GetPositionZ(), maxTarget, owner->CanFly()))
                {
                    target->GetPosition(x, y, z);
                    shortenPath = true;
                }
            }

            bool walk = false;
            if (cOwner && !cOwner->IsPet())
            {
                switch (cOwner->GetMovementTemplate().GetChase())
                {
                    case CreatureChaseMovementType::CanWalk:
                        walk = owner->IsWalking();
                        break;
                    case CreatureChaseMovementType::AlwaysWalk:
                        walk = true;
                        break;
                    default:
                        break;
                }
            }

            DispatchSplineToPosition(owner, x, y, z, walk, shortenPath, maxTarget, forceDest, true);
        }
    }

    return true;
}

//-----------------------------------------------//
template<>
void ChaseMovementGenerator<Player>::DoInitialize(Player* owner)
{
    SetFollower(owner);
    i_path = nullptr;
    _lastTargetPosition.reset();
    _fallbackPositioning = false;
    _toldBound = false;
    _rangeRefusal.Clear();
    _crossing.Reset();
    owner->StopMoving();
    owner->AddUnitState(UNIT_STATE_CHASE);
}

template<>
void ChaseMovementGenerator<Creature>::DoInitialize(Creature* owner)
{
    SetFollower(owner);
    i_path = nullptr;
    _lastTargetPosition.reset();
    _fallbackPositioning = false;
    _toldBound = false;
    _rangeRefusal.Clear();
    _crossing.Reset();
    i_recheckDistance.Reset(0);
    i_leashExtensionTimer.Reset(owner->GetAttackTime(BASE_ATTACK));
    owner->AddUnitState(UNIT_STATE_CHASE);
}

template<class T>
void ChaseMovementGenerator<T>::DoFinalize(T* owner)
{
    owner->ClearUnitState(UNIT_STATE_CHASE | UNIT_STATE_CHASE_MOVE);
    if (Creature* cOwner = owner->ToCreature())
    {
        cOwner->SetCannotReachTarget();
    }
}

template<class T>
void ChaseMovementGenerator<T>::DoReset(T* owner)
{
    // A landing is no end of the chase's step: nothing is told, and the search from there follows
    if (_crossing.Reset())
        owner->ClearUnitState(UNIT_STATE_CHASE_MOVE);

    DoInitialize(owner);
}

template<class T>
void ChaseMovementGenerator<T>::MovementInform(T* owner)
{
    if (!owner->IsCreature())
        return;

    switch (m_currentMode)
    {
        default:
        {
            // Pass back the GUIDLow of the target. If it is pet's owner then PetAI will handle
            if (CreatureAI* AI = owner->ToCreature()->AI())
                AI->MovementInform(CHASE_MOTION_TYPE, GetTarget()->GetGUID().GetCounter());
            break;
        }
        case CHASE_MODE_DISTANCING:
        {
            if (CreatureAI* AI = owner->ToCreature()->AI())
                AI->DistancingEnded();
            break;
        }
    }

    m_currentMode = CHASE_MODE_NORMAL;
}

//-----------------------------------------------//

// Sniffed: a pet catching up to its owner tops out at 2.6x the owner's current run speed.
constexpr float FOLLOW_CATCHUP_MAX_MULTIPLIER = 2.6f;

static float GetTargetSpeedInMotion(Unit* target)
{
    if (!target->movespline->Finalized())
        return target->movespline->Velocity();

    return target->GetSpeed(target->m_movementInfo.GetSpeedType());
}

static Optional<float> GetVelocity(Unit* owner, Unit* target, G3D::Vector3 const& dest, bool playerPet)
{
    Optional<float> speed = {};
    if (owner->IsInCombat() || owner->IsVehicle() || owner->HasUnitFlag(UNIT_FLAG_POSSESSED))
        return speed;

    // Guardians without a pet bar (Mirror Image, Shaman Elementals, ...) keep their own run speed.
    if (owner->IsGuardian() && !owner->IsControllableGuardian())
        return speed;

    bool isPetLike = owner->IsPet() || owner->IsGuardian() || owner->GetGUID() == target->GetCritterGUID() || owner->GetCharmerOrOwnerGUID() == target->GetGUID();

    // For pets/guardians/critters or creature-to-creature follow: sync with target's speed
    if (isPetLike || (owner->IsCreature() && target->IsCreature()))
    {
        speed = GetTargetSpeedInMotion(target);
        // A target that cannot move sets no pace: the follower comes at its own
        if (*speed <= 0.01f)
            return {};

        if (playerPet)
        {
            float distance = owner->GetDistance2d(dest.x, dest.y) - target->GetObjectSize() - (*speed / 2.f);
            if (distance > 0.f)
            {
                float const multiplier = std::min(1.f + (distance / 10.f), FOLLOW_CATCHUP_MAX_MULTIPLIER);
                *speed *= multiplier;
            }
        }
    }

    return speed;
}

static Position const PredictPosition(Unit* target)
{
    Position pos = target->GetPosition();
    // 0.5 - it's time (0.5 sec) between starting movement opcode (e.g. MSG_MOVE_START_FORWARD) and MSG_MOVE_HEARTBEAT sent by client
    float speed = target->GetSpeed(target->m_movementInfo.GetSpeedType()) * 0.5f;
    float orientation = target->GetOrientation();

    if (target->m_movementInfo.HasMovementFlag(MOVEMENTFLAG_FORWARD))
    {
        pos.m_positionX += cos(orientation) * speed;
        pos.m_positionY += std::sin(orientation) * speed;
    }
    else if (target->m_movementInfo.HasMovementFlag(MOVEMENTFLAG_BACKWARD))
    {
        pos.m_positionX -= cos(orientation) * speed;
        pos.m_positionY -= std::sin(orientation) * speed;
    }

    if (target->m_movementInfo.HasMovementFlag(MOVEMENTFLAG_STRAFE_LEFT))
    {
        pos.m_positionX += cos(orientation + M_PI / 2.f) * speed;
        pos.m_positionY += std::sin(orientation + M_PI / 2.f) * speed;
    }
    else if (target->m_movementInfo.HasMovementFlag(MOVEMENTFLAG_STRAFE_RIGHT))
    {
        pos.m_positionX += cos(orientation - M_PI / 2.f) * speed;
        pos.m_positionY += std::sin(orientation - M_PI / 2.f) * speed;
    }

    return pos;
}

static bool IsValidPredictedPosition(Unit* target, Position const& predicted)
{
    Position current = target->GetPosition();

    if (current.GetExactDist2d(&predicted) > 15.0f)
        return false;

    // Check line of sight from current to predicted to avoid clipping through geometry
    if (!target->IsWithinLOS(predicted.GetPositionX(), predicted.GetPositionY(), predicted.GetPositionZ()))
        return false;

    return true;
}

template<class T>
bool FollowMovementGenerator<T>::PositionOkay(Unit* target, bool isPlayerPet, bool& targetIsMoving, uint32 diff)
{
    if (!_lastTargetPosition)
        return false;

    float exactDistSq = target->GetExactDistSq(_lastTargetPosition->GetPositionX(), _lastTargetPosition->GetPositionY(), _lastTargetPosition->GetPositionZ());
    float distanceTolerance = 0.25f;
    // For creatures, increase tolerance
    if (target->IsCreature())
    {
        distanceTolerance += _range + _range;
    }

    if (isPlayerPet)
    {
        targetIsMoving = target->m_movementInfo.HasMovementFlag(MOVEMENTFLAG_FORWARD | MOVEMENTFLAG_BACKWARD | MOVEMENTFLAG_STRAFE_LEFT | MOVEMENTFLAG_STRAFE_RIGHT);
    }

    if (exactDistSq > distanceTolerance)
        return false;

    if (isPlayerPet)
    {
        if (!targetIsMoving)
        {
            if (i_recheckPredictedDistanceTimer.GetExpiry())
            {
                i_recheckPredictedDistanceTimer.Update(diff);
                if (i_recheckPredictedDistanceTimer.Passed())
                {
                    i_recheckPredictedDistanceTimer = 0;
                    return false;
                }
            }

            return true;
        }

        return false;
    }

    return true;
}

// Teleport if stuck and too far away
template<class T>
void FollowMovementGenerator<T>::FetchFollower(T* owner)
{
    Unit* target = GetTarget();
    if (owner->IsCreature() && target->IsPlayer())
    {
        float const distance = owner->GetDistance2d(target);
        if (distance > 20.f)
        {
            float teleX;
            float teleY;
            float teleZ;

            target->GetClosePoint(teleX, teleY, teleZ, owner->GetCombatReach());
            teleZ = owner->GetMapHeight(teleX, teleY, teleZ);
            owner->NearTeleportTo(teleX, teleY, teleZ, target->GetOrientation());
            _lastTargetPosition.reset();
            _lastPredictedPosition.reset();
        }
    }
}

// Whether a follower may jump after the target: not while it walks, jumps, falls or rides
static bool StandsToJump(Unit const* target)
{
    return target->movespline->Finalized() && !target->isMoving() && !target->IsFalling() && !target->IsInFlight() &&
        !target->GetTransport() && !target->GetVehicle();
}

// No way leads to the target: a bot's creature takes the near move after its standing owner that gets there, a jump or
// a run-off. True: it is on its way to the take-off. This generator carries it, so the follow goes on from the landing.
template<class T>
bool FollowMovementGenerator<T>::JumpsAfter(T* owner)
{
    Unit* target = GetTarget();
    if (!owner->IsCreature() || owner->GetCharmerOrOwnerGUID() != target->GetGUID() ||
        !Acore::JumpArc::CrossesByArc(*owner) || owner->GetExactDist2d(target) > Acore::NearMove::LINE_LENGTH)
        return false;

    _jumpOwed = !StandsToJump(target);
    if (_jumpOwed)
        return false;

    float const price = owner->IsInCombat() ? Acore::NearMove::PRICE_FIGHT : Acore::NearMove::PRICE_CALM;
    Acore::NearMove::Answer const answer = Acore::NearMove::Ask(*owner,
        {target->GetPositionX(), target->GetPositionY(), target->GetPositionZ()}, 0.0f, price);
    if (!answer.reachesGoal)
        return false;

    std::optional<Acore::NearMove::JumpWay> way = Acore::NearMove::WayOver(*owner, answer);
    if (!way)
        return false;

    G3D::Vector3 const landing = way->points.back();
    Movement::MoveSplineInit init(owner);
    _crossing.OrderJump(*owner, init, std::move(*way), answer.takeoff);
    Launch(owner, init, landing);
    return true;
}

// A piece of the way to the spline: i_path's first, or the rest of the last way over a connection in a line
template<class T>
void FollowMovementGenerator<T>::LaunchWay(T* owner, bool line)
{
    Movement::MoveSplineInit init(owner);
    if (line)
        _crossing.OrderLine(*owner, init);
    else
        _crossing.Order(*owner, init, *i_path);

    Launch(owner, init, i_path->GetActualEndPosition());
}

// The piece just ordered, at the follow's pace; end: where its way leads
template<class T>
void FollowMovementGenerator<T>::Launch(T* owner, Movement::MoveSplineInit& init, G3D::Vector3 const& end)
{
    Unit* target = GetTarget();
    // Stands at a take-off too
    owner->AddUnitState(UNIT_STATE_FOLLOW_MOVE);
    if (_inheritWalkState)
        init.SetWalk(target->IsWalking());

    if (_inheritSpeed)
        if (Optional<float> velocity = GetVelocity(owner, target, end, owner->IsGuardian()))
            init.SetVelocity(*velocity);

    init.Launch();
}

template<class T>
bool FollowMovementGenerator<T>::DoUpdate(T* owner, uint32 time_diff)
{
    if (!GetTarget() || !GetTarget()->IsInWorld() || !owner->IsInMap(GetTarget()))
        return false;

    if (!owner || !owner->IsAlive())
        return false;

    Creature* cOwner = owner->ToCreature();
    Unit* target = GetTarget();

    // the owner might be unable to move (rooted, without speed or casting), or we have lost the target, pause movement
    if (owner->HasUnitState(UNIT_STATE_NOT_MOVE) || RefusedMove::HasNoSpeed(*owner) ||
        (cOwner && owner->ToCreature()->IsMovementPreventedByCasting()))
    {
        i_path = nullptr;
        owner->StopMoving();
        _lastTargetPosition.reset();
        return true;
    }

    if (_crossing.IsOnLine(*owner))
        return true;

    // At a take-off the way goes on; the target is watched meanwhile
    if (owner->HasUnitState(UNIT_STATE_FOLLOW_MOVE) && owner->movespline->Finalized())
    {
        switch (_crossing.Cross(*owner, time_diff))
        {
            case WayCrossing::Step::Fly:
                return true;
            case WayCrossing::Step::Line:
                LaunchWay(owner, true);
                return true;
            case WayCrossing::Step::End:
                // Short of the target: no arrival
                i_path = nullptr;
                owner->ClearUnitState(UNIT_STATE_FOLLOW_MOVE);
                FetchFollower(owner);
                return true;
            case WayCrossing::Step::Moved:
                _lastTargetPosition.reset();
                _lastPredictedPosition.reset();
                break;
            case WayCrossing::Step::None:
            case WayCrossing::Step::Wait:
                break;
        }
    }

    bool followingMaster = false;
    Pet* oPet = owner->ToPet();
    if (oPet)
    {
        if (target->GetGUID() == oPet->GetOwnerGUID())
            followingMaster = true;
    }

    bool forceDest =
        (followingMaster) || // allow pets following their master to cheat while generating paths
        (GetTarget()->IsPlayer() && GetTarget()->ToPlayer()->IsGameMaster()) // for .npc follow
        ; // closes "bool forceDest", that way it is more appropriate, so we can comment out crap whenever we need to

    bool targetIsMoving = false;
    bool isPlayerPet = owner->IsGuardian() && target->IsPlayer();

    if (_jumpOwed && StandsToJump(target))
    {
        _jumpOwed = false;
        _lastTargetPosition.reset();
        _lastPredictedPosition.reset();
        _waterRefusal.Clear();
    }

    if (PositionOkay(target, isPlayerPet, targetIsMoving, time_diff))
    {
        if (owner->HasUnitState(UNIT_STATE_FOLLOW_MOVE) && owner->movespline->Finalized() && !_crossing.IsAtTakeoff())
        {
            if (EndedShort(owner, i_path.get()))
                _lastTargetPosition.reset();

            owner->ClearUnitState(UNIT_STATE_FOLLOW_MOVE);
            i_path = nullptr;
            MovementInform(owner);

            if (i_recheckPredictedDistance)
            {
                i_recheckPredictedDistanceTimer.Reset(1000);
            }

            owner->SetFacingTo(target->GetOrientation());
        }
    }
    else if (!_waterRefusal.Holds(PlaceOf(owner), PlaceOf(target), getMSTime()))
    {
        Position targetPosition = target->GetPosition();
        _lastTargetPosition = targetPosition;

        // If player is moving and their position is not updated, we need to predict position
        if (targetIsMoving)
        {
            Position predictedPosition = PredictPosition(target);
            if (_lastPredictedPosition && _lastPredictedPosition->GetExactDistSq(&predictedPosition) < 0.25f)
                return true;

            if (IsValidPredictedPosition(target, predictedPosition))
            {
                _lastPredictedPosition = predictedPosition;
                targetPosition = predictedPosition;
                i_recheckPredictedDistance = true;
            }
            else
            {
                _lastPredictedPosition.reset();
                i_recheckPredictedDistance = false;
            }
        }
        else
        {
            i_recheckPredictedDistance = false;
            i_recheckPredictedDistanceTimer.Reset(0);
            _lastPredictedPosition.reset();
        }

        if (!i_path)
            i_path = std::make_unique<PathGenerator>(owner);
        else
            i_path->Clear();

        Position const targetPlace = targetPosition;
        target->MovePositionToFirstCollision(targetPosition, owner->GetCombatReach() + _range, target->ToAbsoluteAngle(_angle.RelativeAngle) - target->GetOrientation());

        float x, y, z;
        targetPosition.GetPosition(x, y, z);

        if (owner->IsHovering())
            owner->UpdateAllowedPositionZ(x, y, z);

        // A pet of the corner search states no place when it follows its master (pathing PA115d1): without a way it
        // stays, as every follower does, and the teleport below fetches it. A vessel's deck answers as before.
        bool const stated = forceDest && !(followingMaster && i_path->IsCornerUnit());
        // The search bound (SearchBound.h): a follower far behind meets it in ordinary play, counted and not told; it
        // then ends as a search without a way (pathing PA158)
        i_path->SetCaller(Acore::CornerPath::Caller::Follow);
        bool success = i_path->CalculatePath(x, y, z, stated);
        // A player bot's follow point is a point the corner search reaches beside its target (pathing PA170, the
        // place rule): the offset's point when the way ends there, else the way to the target itself, ended the
        // follow range before it. An offset point over a shaft or below a ledge lies on another floor, whose way would
        // lead the follower the long way round and away from its target.
        if (owner->IsPlayer() && i_path->IsCornerSearch())
        {
            float const besideYards = owner->GetCombatReach() + _range + 1.0f;
            G3D::Vector3 const& end = i_path->GetActualEndPosition();
            bool const beside = success && !(i_path->GetPathType() & PATHFIND_NOPATH) &&
                targetPlace.GetExactDistSq(end.x, end.y, end.z) <= besideYards * besideYards;
            if (!beside)
            {
                i_path->Clear();
                i_path->SetCaller(Acore::CornerPath::Caller::Follow);
                success = i_path->CalculatePath(targetPlace.GetPositionX(), targetPlace.GetPositionY(),
                    targetPlace.GetPositionZ(), false);
                if (success && !(i_path->GetPathType() & PATHFIND_NOPATH))
                    i_path->ShortenPathUntilDist(G3D::Vector3(targetPlace.GetPositionX(), targetPlace.GetPositionY(),
                        targetPlace.GetPositionZ()), _range);
            }
        }
        if (!success || (i_path->GetPathType() & PATHFIND_NOPATH && (!followingMaster || i_path->IsCornerSearch())))
        {
            if (Acore::WaterWay::IsRefusal(i_path->GetCornerSearch().water))
                _waterRefusal.Note(PlaceOf(owner), PlaceOf(target), getMSTime());

            if (!owner->IsStopped())
                owner->StopMoving();

            if (!JumpsAfter(owner))
                FetchFollower(owner);

            return true;
        }

        _jumpOwed = false;
        LaunchWay(owner, false);
    }

    return true;
}

template<class T>
void FollowMovementGenerator<T>::DoInitialize(T* owner)
{
    SetFollower(owner);
    i_path = nullptr;
    _lastTargetPosition.reset();
    // else a place predicted before an arc could end the search from the landing
    _lastPredictedPosition.reset();
    _crossing.Reset();
    _jumpOwed = false;
    owner->AddUnitState(UNIT_STATE_FOLLOW);
}

template<class T>
void FollowMovementGenerator<T>::DoFinalize(T* owner)
{
    owner->ClearUnitState(UNIT_STATE_FOLLOW | UNIT_STATE_FOLLOW_MOVE);
}

template<class T>
void FollowMovementGenerator<T>::DoReset(T* owner)
{
    DoInitialize(owner);
}

template<class T>
void FollowMovementGenerator<T>::MovementInform(T* owner)
{
    if (!owner->IsCreature())
        return;

    // Pass back the GUIDLow of the target. If it is pet's owner then PetAI will handle
    if (CreatureAI* AI = owner->ToCreature()->AI())
        AI->MovementInform(FOLLOW_MOTION_TYPE, GetTarget()->GetGUID().GetCounter());
}

//-----------------------------------------------//

template void ChaseMovementGenerator<Player>::DoFinalize(Player*);
template void ChaseMovementGenerator<Creature>::DoFinalize(Creature*);
template void ChaseMovementGenerator<Player>::DoReset(Player*);
template void ChaseMovementGenerator<Creature>::DoReset(Creature*);
template bool ChaseMovementGenerator<Player>::DoUpdate(Player*, uint32);
template bool ChaseMovementGenerator<Creature>::DoUpdate(Creature*, uint32);
template void ChaseMovementGenerator<Unit>::MovementInform(Unit*);

template void ChaseMovementGenerator<Creature>::SetOffsetAndAngle(std::optional<ChaseRange>, std::optional<ChaseAngle>);
template void ChaseMovementGenerator<Creature>::SetNewTarget(Unit*);
template void ChaseMovementGenerator<Creature>::DistanceYourself(Creature*, float);
template void ChaseMovementGenerator<Player>::SetOffsetAndAngle(std::optional<ChaseRange>, std::optional<ChaseAngle>);
template void ChaseMovementGenerator<Player>::SetNewTarget(Unit*);
template void ChaseMovementGenerator<Player>::DistanceYourself(Player*, float);

template void FollowMovementGenerator<Player>::DoInitialize(Player*);
template void FollowMovementGenerator<Creature>::DoInitialize(Creature*);
template void FollowMovementGenerator<Player>::DoFinalize(Player*);
template void FollowMovementGenerator<Creature>::DoFinalize(Creature*);
template void FollowMovementGenerator<Player>::DoReset(Player*);
template void FollowMovementGenerator<Creature>::DoReset(Creature*);
template bool FollowMovementGenerator<Player>::DoUpdate(Player*, uint32);
template bool FollowMovementGenerator<Creature>::DoUpdate(Creature*, uint32);

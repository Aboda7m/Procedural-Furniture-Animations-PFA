#include "core/Brain.h"

#include <algorithm>
#include <array>

namespace PFA::Core
{
    namespace
    {
        // Skyrim units and seconds.
        constexpr float kWristUp = 4.5f, kDrop = 30.0f, kStepTime = 7.0f / 30.0f, kStepLift = 7.0f, kLead = 13.0f, kBehind = 9.0f;
        constexpr float kProbe = 62.0f, kHeadGap = 9.0f, kGripGap = 20.0f, kMinTop = 20.0f, kPalmFwd = 5.0f, kPalmOff = 1.0f;
        // Hands that hold on: the arm no longer than this share of its length; asked on with less than kHoldSlack
        // units of room left for kHoldWait seconds (kHoldWaitHurried when asked on faster than kHoldHurry units a
        // second), they let go.
        constexpr float kHoldMost = 0.96f, kHoldSlack = 1.5f, kHoldWait = 0.25f, kHoldWaitHurried = 0.1f, kHoldHurry = 80.0f, kHoldLag = 2.0f;
        constexpr float kSign[2] = { -1.0f, 1.0f };  // left, right
        // The arm's own room. A wall stands down the middle of the chest (across the line of the shoulders): a hand
        // takes no spot nearer to it than kOwnSide, and leaves one that has come nearer than kOwnLeast as the body
        // turned or was carried. An arm is taken out to no spot nearer than kFoldTake of its length and leaves one
        // nearer than kFoldLeast; from kFoldRoom on it holds the body off. Longer than kDrawnMost it leaves too.
        constexpr float kOwnSide = 2.0f, kOwnLeast = 0.75f, kFoldTake = 0.56f, kFoldLeast = 0.48f, kFoldRoom = 0.51f, kDrawnMost = 0.985f;
        // Pushed against a wall: the hands hold the body off with the arm at kBraceRoom of its length, for kBraceFor seconds
        // of pushing; over the next kGiveFor they give way to kFoldRoom; then it is against the wall.
        constexpr float kBraceRoom = 0.8f, kBraceFor = 0.8f, kGiveFor = 1.4f;
        // Driven hard its arms tire in kTires seconds, and come back in kRests; on the ground its chest goes down by kSag, and by
        // up to kDip more at each hit. No arm is folded shorter there than kSagFold of its length.
        constexpr float kTires = 1.6f, kRests = 2.5f, kEasedFor = 1.5f, kSag = 11.0f, kDip = 4.0f, kSagFold = 0.5f;
        constexpr float kStrainWait = 0.07f, kPressWait = 0.12f;
        constexpr float kAssistRange = 30.0f;        // auto-walk: how far beyond the hands' range a thing is still gone to

        bool CarryKind(PostureKind k) { return k == PostureKind::kHeld || k == PostureKind::kCrawl || k == PostureKind::kOnFront; }
        bool FreeKind(PostureKind k) { return k == PostureKind::kStand || k == PostureKind::kSit; }
    }

    const char* ToString(State a_state)
    {
        constexpr const char* names[] = { "off", "idle", "walk", "climb", "lean", "reach", "press", "hold" };
        return names[static_cast<int>(a_state)];
    }
    const char* ToString(Behaviour a_behaviour)
    {
        constexpr const char* names[] = { "ignore", "lean on it", "brace against it", "grip the bars", "hands on its top" };
        return names[static_cast<int>(a_behaviour)];
    }

    void Brain::Reset()
    {
        const auto seq = m_tableSeq;
        *this          = {};
        m_tableSeq     = seq;
    }

    bool Brain::Planted(int a_side, Vec3& a_world) const
    {
        if (m_state == State::kOff || m_state == State::kIdle || m_step[a_side].on || m_noSolid[a_side] || (!m_carry && !m_onWall[a_side])) {
            return false;
        }
        a_world = m_plant[a_side];
        return true;
    }

    bool Brain::Drift(Vec3& a_toward, float& a_units) const
    {
        a_toward = m_driftToward;
        a_units  = m_drift;
        return m_driftOn;
    }

    bool Brain::Room(int a_side, Vec3& a_toward, float& a_room) const
    {
        if (!m_roomOn[a_side]) {
            return false;
        }
        a_toward = m_roomToward[a_side];
        a_room   = m_room[a_side];
        return true;
    }

    bool Brain::RoomIn(int a_side, Vec3& a_toward, float& a_room) const
    {
        if (!m_inOn[a_side]) {
            return false;
        }
        a_toward = m_inToward[a_side];
        a_room   = m_in[a_side];
        return true;
    }

    void Brain::Enter(State a_state)
    {
        m_state   = a_state;
        m_stateT  = m_time;
        m_changed = true;
    }

    void Brain::Release(State a_to)
    {
        for (int s = 0; s < 2; ++s) {
            m_onWall[s] = m_noSolid[s] = m_waits[s] = false;
            m_retry[s]  = 0.0f;
            if (a_to == State::kIdle) {
                m_step[s].on = false;
            }
        }
        m_behaviour = Behaviour::kIgnore;
        Enter(a_to);
    }

    void Brain::StartStep(int s, const Vec3& a_targetBody, const BodyFrame& a_body, bool a_slow)
    {
        const Vec3 b    = a_body.ToWorld(a_targetBody);
        const float dist = Len(a_body.ToBody(b) - a_body.ToBody(m_plant[s]));
        // a body that travels fast needs its hands down again sooner: two hands take turns, so one step may last
        // about as long as the body takes to go 12 units
        const float usual = (kStepTime + dist / 5.0f / 30.0f) * (a_slow ? 2.2f : 1.0f);
        const float quick = a_slow ? usual : (std::min)(usual, (std::max)(0.11f, 12.0f / (std::max)(m_speed, 1.0f)));
        m_step[s]       = { true, m_time, quick, m_plant[s], b };
        ++m_steps;
    }

    // where a hand is this frame, planted or on its way (body frame)
    Vec3 Brain::HandPos(int s, const BodyFrame& a_body, float a_edge, bool a_haveShoulder)
    {
        Step& st = m_step[s];
        if (!st.on) {
            return a_body.ToBody(m_plant[s]);
        }
        const Vec3  a = a_body.ToBody(st.a), b = a_body.ToBody(st.b);
        const float t = std::clamp((m_time - st.t0) / (std::max)(st.dur, 1e-3f), 0.0f, 1.0f);
        const float u = Smooth(t);
        const float lift = kStepLift * std::sin(kPi * t);
        Vec3        p;
        if (m_onWall[s]) {
            p = Lerp(a, b, u);
            p.y -= lift * 0.6f;
        } else if (b.z > a.z + 8.0f) {  // up onto a top: forward to its face, up the face, over the edge
            const float face = (std::min)(b.y, a_edge - 7.0f);
            p.x = a.x + (b.x - a.x) * u;
            p.y = t < 0.7f ? a.y + (face - a.y) * Smooth(t / 0.4f) : face + (b.y - face) * Smooth((t - 0.7f) / 0.3f);
            p.z = t < 0.75f ? a.z + (b.z + 6.0f - a.z) * Smooth((t - 0.2f) / 0.55f) : b.z + 6.0f * (1.0f - Smooth((t - 0.75f) / 0.25f));
        } else {
            p   = Lerp(a, b, u);
            p.z = (std::max)(p.z, (std::min)(a.z, b.z)) + lift;
        }
        if (a_haveShoulder) {  // never through the shoulder: that is where arms knot
            const Vec3 d = p - m_lastShoulder[s];
            if (Len(d) < 19.0f) {
                p = m_lastShoulder[s] + Norm(Len(d) > 1e-3f ? d : Vec3{ 0, 1, 0 }) * 19.0f;
            }
        }
        if (t >= 1.0f) {
            m_plant[s] = st.b;
            st.on      = false;
        }
        return p;
    }

    void Brain::Update(const Input& in, IWorld& a_world, const BrainParams& a_params, Command& out)
    {
        const Feedback& fb   = *in.feedback;
        const BodyFrame body = fb.body;
        const Posture&  po   = fb.posture;
        m_time += in.dt;
        // A scene that is turned carries a body that lies away from the middle of the turn sideways, though the actor's own
        // place hardly moves: the travel that counts for the hands is that of the chest.
        {
            const Vec3 ahead = QRot(in.modelToWorld.q, { 0, 1, 0 });
            if (in.dt > 1e-4f) {
                const float by = std::atan2(m_ahead.x * ahead.y - m_ahead.y * ahead.x, m_ahead.x * ahead.x + m_ahead.y * ahead.y) / in.dt;
                m_turning += ((std::fabs(by) < 6.0f ? by : 0.0f) - m_turning) * EaseShare(0.3f, in.dt);
            }
            m_ahead = ahead;
        }
        const Vec3 arm    = body.ToWorld((fb.shoulder[0] + fb.shoulder[1]) * 0.5f) - in.modelToWorld.t;
        const Vec3 travel = in.velocity + Vec3{ -arm.y, arm.x, 0.0f } * m_turning;
        m_speed = std::sqrt(travel.x * travel.x + travel.y * travel.y) / (std::max)(fb.body.scale, 1e-3f);
        m_roomOn[0] = m_roomOn[1] = false;   // said again below, each frame the hands hold on: never left standing by a frame that returns early
        m_inOn[0] = m_inOn[1] = false;

        out              = {};
        out.modelToWorld = in.modelToWorld;
        out.hasFloor     = in.hasFloor;
        out.floorZ       = in.floorZ;
        out.limits       = m_limits;
        out.tableSeq     = m_tableSeq;
        out.twist        = a_params.twist;
        if (!in.eligible || fb.frames == 0) {
            if (m_state != State::kOff) {
                Reset();
                m_changed = true;
            }
            out.limits   = m_limits;
            out.tableSeq = m_tableSeq;
            return;
        }

        // ── take the actor: read its posture once, pick the behaviour set ──
        if (m_state == State::kOff) {
            // Hands that carry weight are hands on the floor. A body that only resembles crawling (kneeling upright
            // behind a partner, hands on its hips) is not walked on its hands: it gets the arms-only behaviour.
            const bool handsDown = (std::min)(fb.clipHand[0].z, fb.clipHand[1].z) < 16.0f || po.kind == PostureKind::kHeld;
            const bool carry = CarryKind(po.kind) && a_params.carry && handsDown;
            const bool free = FreeKind(po.kind) && a_params.freeHands;
            const bool any  = !carry && !free && a_params.anyPose && a_params.freeHands;
            if (!carry && !free && !any) {
                return;  // no tested template is near this pose: leave the clip alone
            }
            m_carry   = carry;
            m_any     = any;
            m_posture = po.kind;
            m_limits  = { po.raiseRoom, po.foldRoom, po.spineFlex };
            ++m_tableSeq;
            for (int s = 0; s < 2; ++s) {
                m_sideX[s]   = fb.clipShoulder[s].x * 1.25f;
                m_plant[s]   = body.ToWorld({ fb.clipHand[s].x, fb.clipHand[s].y, carry ? kWristUp : fb.clipHand[s].z });
                m_step[s]    = {};
                m_onWall[s]  = m_noSolid[s] = m_waits[s] = false;
            }
            m_clipDrop     = fb.clipShoulder[0].z - kWristUp;
            m_walkSh       = kDrop;
            m_mismatch     = 0.0f;
            m_haveShoulder = false;
            Enter(carry ? State::kWalk : State::kIdle);
            out.limits   = m_limits;
            out.tableSeq = m_tableSeq;
        }
        // m_any: the pose came near a template after all: let go, and it is taken again with that template's behaviour
        // With room either side of the match limit (1.6), so a clip that sways across it does not switch the body
        // between "trunk driven" and "arms only" every second: a template is taken up below 1.4 and given up above 1.9.
        const bool handsNow = (std::min)(fb.clipHand[0].z, fb.clipHand[1].z) < 12.0f || po.kind == PostureKind::kHeld;
        const bool misfit = m_any ? (((CarryKind(po.kind) && a_params.carry && handsNow) || FreeKind(po.kind)) && po.distance < 1.4f)
                            : po.kind == PostureKind::kNone ? po.distance > 1.9f
                            : m_carry ? !CarryKind(po.kind) : !FreeKind(po.kind);
        if (misfit) {
            m_mismatch += in.dt;
            if (m_mismatch > 0.75f) {  // the animation changed to a pose this set does not fit
                Reset();
                m_changed    = true;
                out.limits   = m_limits;
                out.tableSeq = m_tableSeq;
                return;
            }
        } else {
            m_mismatch = 0.0f;
        }
        if (fb.tableSeq != m_tableSeq || fb.tableCount < 2) {
            return;  // the solver has not measured this pose's range yet (one frame)
        }

        // ── this pose's range ──
        float reachHigh = -1e9f, leanTop = -1e9f;
        for (int i = 0; i < fb.tableCount; ++i) {
            const auto& z = fb.table[static_cast<std::size_t>(i)];
            reachHigh     = (std::max)(reachHigh, z.shoulderZ);
            leanTop       = (std::max)(leanTop, z.shoulderZ - z.clearance);
        }
        const auto leanShoulder = [&](float a_top) {
            float best = reachHigh;
            for (int i = 0; i < fb.tableCount; ++i) {
                const auto& z = fb.table[static_cast<std::size_t>(i)];
                if (z.shoulderZ - z.clearance >= a_top && z.shoulderZ < best) {
                    best = z.shoulderZ;
                }
            }
            return best;
        };

        // ── geometry, body frame ──
        const Vec3  sh[2]  = { fb.shoulder[0], fb.shoulder[1] };
        const float reach  = fb.armLength[0] > 1.0f ? fb.armLength[0] : 39.0f;
        const Vec3  chestMid = (sh[0] + sh[1]) * 0.5f, chestLine = Len(sh[1] - sh[0]) > 1.0f ? Norm(sh[1] - sh[0]) : Vec3{ 1, 0, 0 };
        const auto  ownSide  = [&](int s, const Vec3& p) { return kSign[s] * Dot(p - chestMid, chestLine); };   // how far on its own side of the chest
        // where a hand is that has a bar in its palm: on the outer side of it
        const auto  onBar = [&](int s, const Vec3& a_bar) { return Vec3{ a_bar.x + kSign[s] * (m_gripR + kPalmOff), a_bar.y - kPalmFwd, sh[s].z + (s == 0 ? 13.0f : 7.0f) }; };
        const float shY    = (std::max)(sh[0].y, sh[1].y);
        const float shZ    = (sh[0].z + sh[1].z) * 0.5f;
        const float headFront = fb.head.y + 9.0f, hipsFront = fb.com.y + 12.0f;
        // once engaged, what was seen then is kept: from on top of a bed or with the chest at a wall the rays no longer
        // show the thing as it looked on the way in
        const bool  engaged = m_state != State::kWalk && m_state != State::kIdle;
        if (!engaged) {
            m_env = *in.env;
        }
        const Env&  env    = m_env;
        const Vec3  n      = body.DirToBody(env.faceNormal);
        const Vec3  P      = body.ToBody(env.facePoint);
        // carrying hands walk up to what is ahead; free hands only take what the body squarely faces (within about 35 degrees)
        const bool  facing = env.kind != Ahead::kNone && n.y < (m_carry ? -0.5f : -0.82f);
        const auto  edgeAt = [&](float x) { return P.y - (x - P.x) * n.x / n.y; };
        const float edge   = facing ? edgeAt(0.0f) : 1e9f;
        const float top    = env.kind == Ahead::kTop ? (env.topZ - body.origin.z) / body.scale : 0.0f;
        const float speed  = Dot(in.velocity, body.forward) / body.scale;
        const float probe  = m_carry ? kProbe : reach * 0.9f;   // free hands: not before an arm can get there
        const bool  seen   = facing && edge - shY < probe && m_time >= m_ignoreUntil;
        // out of range has to last: a clip that rocks the shoulders, or a look that loses the thing for one pass, must not
        // make the hands let go and reach again several times a second
        const bool  goneNow = !facing || edge - shY > probe + (m_carry ? 15.0f : 3.0f);
        m_goneFor           = goneNow ? m_goneFor + in.dt : 0.0f;
        const bool  gone    = m_goneFor > (m_carry || speed > -3.0f ? 0.5f : 0.12f);   // backing away: the hands come off at once
        m_gap               = facing ? edge - shY : 0.0f;
        m_probe             = probe;
        m_facing            = n.y;

        float pairOff = 0.0f;
        bool  havePairOff = false;
        // ── which behaviour (decided while nothing is engaged, kept afterwards) ──
        if (m_state == State::kWalk || m_state == State::kIdle) {
            Behaviour b = Behaviour::kIgnore;
            pairOff     = 0.0f;
            havePairOff = false;
            if (facing) {
                if (env.kind == Ahead::kTop && top >= kMinTop) {
                    if (m_carry) {
                        b = top <= leanTop ? Behaviour::kLean : Behaviour::kBrace;
                    } else {
                        b = top > shZ - 8.0f ? Behaviour::kBrace : top >= shZ - reach * 0.9f ? Behaviour::kProp : Behaviour::kIgnore;
                    }
                } else if (env.kind == Ahead::kWall) {
                    b = Behaviour::kBrace;
                } else if (env.kind == Ahead::kBars) {
                    // each hand takes the bar nearest its own side, never the same one
                    b = Behaviour::kBrace;
                    // Each hand takes the bar nearest its own shoulder, never the same one, however far apart the bars
                    // are, as long as the arm gets there without locking straight. One bar in range: one hand grips.
                    const float lim = reach * 0.85f;
                    int         pick[2] = { -1, -1 };
                    std::vector<float> xs;
                    std::vector<bool>  mine[2];
                    for (const auto& bar : env.bars) {
                        const Vec3 at = body.ToBody(bar.point);
                        xs.push_back(at.x);
                        for (int s = 0; s < 2; ++s) {   // a hand's own side of the chest only
                            mine[s].push_back(ownSide(s, { at.x + kSign[s] * (bar.halfWidth + kPalmOff), at.y - kPalmFwd, sh[s].z }) >= kOwnSide);
                        }
                    }
                    // The two hands are placed as a pair: of every left-bar / right-bar couple both arms can get to, the
                    // one with the least reach in total. So when both hands are nearest the same bar, the hand on that
                    // bar's side has it and the other takes the next one over; they never share a bar and never cross.
                    float bestPair = 1e9f;
                    for (std::size_t i = 0; i < xs.size(); ++i) {
                        for (std::size_t j = 0; j < xs.size(); ++j) {
                            const float offL = std::fabs(xs[i] - sh[0].x), offR = std::fabs(xs[j] - sh[1].x);
                            if (xs[j] > xs[i] + 4.0f && offL < lim && offR < lim && mine[0][i] && mine[1][j] && offL + offR < bestPair) {
                                bestPair = offL + offR;
                                pick[0]  = static_cast<int>(i);
                                pick[1]  = static_cast<int>(j);
                            }
                        }
                    }
                    if (pick[0] < 0) {   // no couple in range: the one bar goes to the hand it is nearest, on its own side
                        float best = lim;
                        for (int s = 0; s < 2; ++s) {
                            for (std::size_t i = 0; i < xs.size(); ++i) {
                                const float off = std::fabs(xs[i] - sh[s].x);
                                if (off < best && mine[s][i]) {
                                    best        = off;
                                    pick[s]     = static_cast<int>(i);
                                    pick[1 - s] = -1;
                                }
                            }
                        }
                    }
                    m_gripOk[0] = pick[0] >= 0;
                    m_gripOk[1] = pick[1] >= 0;
                    m_gripI[0]  = pick[0];
                    m_gripI[1]  = pick[1];
                    if (m_gripOk[0] || m_gripOk[1]) {
                        b       = Behaviour::kGrip;
                        float r = 0.0f;
                        int   n = 0;
                        for (int s = 0; s < 2; ++s) {
                            if (pick[s] >= 0) {
                                r += env.bars[static_cast<std::size_t>(pick[s])].halfWidth;
                                ++n;
                            }
                        }
                        m_gripR = r / static_cast<float>(n);
                    }
                    if (pick[0] >= 0 && pick[1] >= 0) {   // how far off the middle of its pair of bars the body stands
                        pairOff     = ((xs[static_cast<std::size_t>(pick[0])] - sh[0].x) + (xs[static_cast<std::size_t>(pick[1])] - sh[1].x)) * 0.5f;
                        havePairOff = true;
                    }
                }
            }
            m_behaviour = b;
            m_top       = top;
        }
        // ── what the body could walk to by itself (scene mode's auto-walk) ──
        m_assist = {};
        if (facing && m_behaviour != Behaviour::kIgnore && m_behaviour != Behaviour::kLean && m_time >= m_ignoreUntil) {
            const float gap = edge - shY;
            if (m_state == State::kWalk || m_state == State::kIdle) {
                m_assistSide = havePairOff && std::fabs(pairOff) > (m_assistSide ? 1.5f : 4.0f) && std::fabs(pairOff) < 24.0f;
                if (m_assistSide) {
                    m_assist.x = pairOff;   // first stand evenly before the two bars
                } else if (gap < probe + kAssistRange) {
                    m_assist.y = (std::max)(gap - (probe - 6.0f), 5.0f);   // then in, until the hands go out
                }
            } else if (m_state == State::kReach && !m_carry) {
                const bool waiting = (!m_onWall[0] && !m_noSolid[0]) || (!m_onWall[1] && !m_noSolid[1]);
                if (waiting && gap > 10.0f) {
                    m_assist.y = 5.0f;   // nearer, until both hands have their place
                }
            }
        } else {
            m_assistSide = false;
        }
        const float topNow = m_top;
        const bool  grip   = m_behaviour == Behaviour::kGrip;

        // ── hands this frame ──
        // A hand that is not driven (busy on a partner, or a free one on nothing) is where the clip has it: it leaves
        // from there when it is, not from where it last was; and it is not one that steps and keeps the other waiting.
        for (int s = 0; s < 2; ++s) {
            if (in.holdsPartner[s] || (!m_carry && !m_onWall[s])) {
                m_step[s].on = false;
                m_plant[s]   = body.ToWorld(in.holdsPartner[s] ? fb.clipHand[s] : fb.hand[s]);
                if (in.holdsPartner[s] && m_onWall[s]) {
                    m_onWall[s] = false;
                    m_waits[s]  = true;
                }
            }
        }
        Vec3 hp[2];
        for (int s = 0; s < 2; ++s) {
            hp[s] = HandPos(s, body, edge, m_haveShoulder);
        }
        bool onTop[2];
        for (int s = 0; s < 2; ++s) {
            onTop[s] = m_behaviour == Behaviour::kLean && !m_step[s].on && body.ToBody(m_plant[s]).z > topNow - 1.0f;
        }
        const bool anyOnTop = onTop[0] || onTop[1], allOnTop = onTop[0] && onTop[1];

        // ── state changes ──
        const State before = m_state;
        switch (m_state) {
        case State::kWalk:
            if (seen && m_behaviour == Behaviour::kLean) {
                Enter(State::kClimb);
            } else if (seen && (m_behaviour == Behaviour::kBrace || grip)) {
                Enter(State::kReach);
            }
            break;
        case State::kIdle:
            if (seen && (m_behaviour == Behaviour::kBrace || grip || m_behaviour == Behaviour::kProp) &&
                (!a_params.requireApproach || speed > a_params.approachSpeed)) {
                for (int s = 0; s < 2; ++s) {  // the hands leave from where the clip has them now
                    m_plant[s] = body.ToWorld(fb.clipHand[s]);
                }
                Enter(State::kReach);
            }
            break;
        case State::kClimb:
            if (hipsFront >= edge - 2.0f) {
                Enter(State::kLean);
            } else if (gone) {
                Release(State::kWalk);
            }
            break;
        case State::kLean:
            if (gone || (facing && hipsFront < edge - 30.0f)) {
                Release(State::kWalk);
            }
            break;
        case State::kReach: {
            const bool placed[2] = { m_onWall[0] && !m_step[0].on, m_onWall[1] && !m_step[1].on };
            if (gone) {
                Release(m_carry ? State::kWalk : State::kIdle);
            } else if ((placed[0] || m_noSolid[0]) && (placed[1] || m_noSolid[1])) {
                if (placed[0] || placed[1]) {
                    Enter(State::kPress);
                } else if (m_time - m_stateT > 1.0f) {  // nothing solid for either hand: this is air, walk on
                    m_ignoreUntil = m_time + 2.0f;
                    Release(m_carry ? State::kWalk : State::kIdle);
                }
            }
            break;
        }
        case State::kPress:
            if (gone) {
                Release(m_carry ? State::kWalk : State::kIdle);
            } else if (headFront >= edge - (grip ? kGripGap : kHeadGap)) {
                Enter(State::kHold);
            }
            break;
        case State::kHold:
            if (gone) {
                Release(m_carry ? State::kWalk : State::kIdle);
            }
            break;
        default:
            break;
        }
        // Free hands that are on something hold the body there. Each says how far the body may still be carried the
        // way that draws its arm out (level, from the hand to the shoulder) before the arm is as long as it
        // comfortably gets; whoever carries the body stops it there, so the hand stays on its spot and the arm is
        // not drawn out straight. Asked on against that for a moment, the hands let go, and the body is free.
        // (Before 0.1.25 nothing held it: the arm went straight, the hand was dragged off its spot, and a quarter
        // of a second later it let go.)
        bool asked = false;
        Vec3 want  = body.DirToBody(in.wanted) * (1.0f / body.scale);
        want.z     = 0.0f;
        const float wantSpeed = Len(want);
        if (a_params.holdOn && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold)) {
            for (int s = 0; s < 2; ++s) {
                if (!m_onWall[s] || m_step[s].on || m_noSolid[s] || in.holdsPartner[s]) {
                    continue;
                }
                const Vec3  d     = sh[s] - hp[s];
                const float level = std::sqrt(d.x * d.x + d.y * d.y), most = reach * kHoldMost;
                if (level < 1.0f) {
                    continue;   // the hand straight under or over its shoulder: no way is the way out
                }
                const Vec3  u{ d.x / level, d.y / level, 0.0f };
                float       room = most > std::fabs(d.z) ? std::sqrt(most * most - d.z * d.z) - level : -level;
                // what is read here is a frame or two old by the time the body is stopped by it: it has gone on that long
                const Vec3 going = body.DirToBody(in.velocity) * (1.0f / body.scale);
                room -= (std::max)(going.x * u.x + going.y * u.y, 0.0f) * in.dt * kHoldLag;
                Vec3        to   = body.DirToWorld(u);
                to.z             = 0.0f;
                m_roomOn[s]      = true;
                m_roomToward[s]  = Norm(to);
                m_room[s]        = (std::max)(room, 0.0f) * body.scale;
                // (a little wider than the mover's own test of which rooms are in its way, so that whatever it is
                // stopped by here is let go of)
                asked            = asked || (wantSpeed > 0.5f && Dot(want, u) / wantSpeed > 0.05f && room < kHoldSlack);
            }
        }
        // The other way: carried toward what its hands are on, the body comes no nearer than an arm folds. Asked on
        // against that for a moment, those hands go to a spot further off (wider, higher or lower) or let go.
        // (Before 0.1.28 the arm was pressed together and the hand pushed through the thing.)
        bool       pressed[2] = { false, false };
        const Vec3 trunk  = (sh[0] + sh[1]) * 0.5f - fb.pelvis;
        const bool stages = a_params.holdOn && a_params.press && m_behaviour == Behaviour::kBrace && facing && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold);
        const bool pins   = stages && !m_carry && trunk.z > 0.6f * Len(trunk);   // a body that is upright has its front to the wall
        if (!stages || edge - shY > reach * (m_press == Press::kPinned ? 0.75f : 1.05f)) {
            m_press   = Press::kNone;
            m_against = 0.0f;
        }
        // (carried along the wall is not pushed against it: the hands walk or let go as before)
        const bool  along = wantSpeed > 0.5f && want.y < 0.5f * wantSpeed;
        // Pushed into it by the scene: softly the arms keep it off, hard they can't.
        const bool  knows  = in.drive >= 0.0f && a_params.armsHard > 0.0f;
        const bool  onIt   = m_state == State::kReach || m_state == State::kPress || m_state == State::kHold;
        const bool  into   = !onIt || !facing || Dot(in.driveWay, body.DirToWorld(n * -1.0f)) > -0.2f;   // (not one that is pulled away from it)
        const float hard   = knows && into ? Smooth(std::clamp((in.drive - a_params.armsSoft) / (std::max)(a_params.armsHard - a_params.armsSoft, 1.0f), 0.0f, 1.0f)) : 0.0f;
        m_driven += std::clamp(hard - m_driven, -in.dt / kRests, in.dt / kTires);
        const float give = (std::max)(std::clamp((m_against - kBraceFor) / kGiveFor, 0.0f, 1.0f), m_driven), fold = stages && !along ? kBraceRoom + (kFoldRoom - kBraceRoom) * give : kFoldRoom;
        if (a_params.holdOn && m_press != Press::kPinned && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold)) {
            for (int s = 0; s < 2; ++s) {
                if (!m_onWall[s] || m_step[s].on || m_noSolid[s] || in.holdsPartner[s]) {
                    continue;
                }
                const Vec3  d     = hp[s] - sh[s];
                const float level = std::sqrt(d.x * d.x + d.y * d.y), least = reach * fold;
                if (level < 1.0f || std::fabs(d.z) >= least) {
                    continue;   // far enough above or below: however near the body comes the arm is long enough
                }
                const Vec3  u{ d.x / level, d.y / level, 0.0f };
                const Vec3  going = body.DirToBody(in.velocity) * (1.0f / body.scale);
                const float room  = level - std::sqrt(least * least - d.z * d.z) - (std::max)(going.x * u.x + going.y * u.y, 0.0f) * in.dt * kHoldLag;
                Vec3        to    = body.DirToWorld(u);
                to.z              = 0.0f;
                m_inOn[s]         = true;
                m_inToward[s]     = Norm(to);
                m_in[s]           = (std::max)(room, 0.0f) * body.scale;
                pressed[s]        = wantSpeed > 0.5f && Dot(want, u) / wantSpeed > 0.05f && room < kHoldSlack;
            }
        }
        if (stages && !along && m_press != Press::kPinned && ((!in.holdsPartner[0] && !m_noSolid[0]) || (!in.holdsPartner[1] && !m_noSolid[1]))) {
            // From the moment a hand goes out it is the wall that counts, not where the hand has got to: a body carried on
            // while its hands were still on their way was at half an arm's length before they held it.
            Vec3 into       = body.DirToWorld(n * -1.0f);
            into.z          = 0.0f;
            const Vec3  going = body.DirToBody(in.velocity) * (1.0f / body.scale);
            const float room  = (edge - shY) * -n.y - (reach * fold + kWristUp) - (std::max)(-Dot(going, n), 0.0f) * in.dt * kHoldLag;
            m_inOn[0]         = true;
            m_inOn[1]         = false;
            m_inToward[0]     = Norm(into);
            m_in[0]           = (std::max)(room, 0.0f) * body.scale;
            pressed[0]        = wantSpeed > 0.5f && room < kHoldSlack;
            pressed[1]        = false;
        }
        if (stages && !along && m_press != Press::kPinned) {
            // pushed on it goes from stage to stage; left alone the arms win back what they gave
            const bool on = pressed[0] || pressed[1];
            m_against     = std::clamp(m_against + (on ? in.dt : wantSpeed > 0.5f ? 0.0f : -0.5f * in.dt), 0.0f, kBraceFor + kGiveFor);
            const bool held = m_inOn[0] || m_inOn[1];
            m_press         = !held ? Press::kNone : give > 0.15f ? Press::kGives : Press::kHoldsOff;
            if ((on || (m_driven > 0.98f && held)) && give >= 0.98f && pins) {
                m_press   = Press::kPinned;
                m_inOn[0] = m_inOn[1] = false;
            }
            if (give < 1.0f) {
                pressed[0] = pressed[1] = false;   // (the hands stay where they are while the arms give)
            }
        }
        // Against it, and no longer driven so hard: it gets its arms between them again and pushes itself off.
        m_eased = m_press == Press::kPinned && knows && hard < 0.5f && wantSpeed < 0.5f ? m_eased + in.dt : 0.0f;
        if (m_eased > kEasedFor) {
            m_eased   = 0.0f;
            m_press   = Press::kGives;
            m_against = 0.0f;
            m_driven  = 0.9f;
        }
        const bool pinned = m_press == Press::kPinned;
        m_pressFor        = pressed[0] || pressed[1] ? m_pressFor + in.dt : 0.0f;
        m_pullFor = asked ? m_pullFor + in.dt : 0.0f;
        if (m_pullFor > (wantSpeed > kHoldHurry ? kHoldWaitHurried : kHoldWait)) {
            m_pullFor     = 0.0f;
            m_pulled      = true;
            m_roomOn[0] = m_roomOn[1] = false;
            m_ignoreUntil = m_time + 1.0f;
            Release(m_carry ? State::kWalk : State::kIdle);
        }
        // A hand whose arm is strained leaves its spot, each on its own: drawn out or left behind, pressed together, or
        // come over the middle of the chest because the body turned or was carried past it. Pressed together it goes
        // straight to a better spot when there is one; else it waits a little.
        if (a_params.holdOn && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold)) {
            const bool hurryOn = m_pressFor > kPressWait;
            bool       left = false, squeezed = false;
            for (int s = 0; s < 2; ++s) {
                // (hands that carry weight and are not on the thing yet are on the floor before it: they go once left well behind)
                const bool  there = (m_carry || (m_onWall[s] && !m_noSolid[s])) && !m_step[s].on && !in.holdsPartner[s];
                const Vec3  d     = hp[s] - sh[s];
                const float share = Len(d) / reach;
                // (the middle of the chest is not waited for: a hand leaves in time not to come over it, however fast)
                const float own = ownSide(s, hp[s]), comes = there && m_ownWas[s] < 1e5f ? (std::max)(m_ownWas[s] - own, 0.0f) : 0.0f;   // (a frame)
                m_ownWas[s]     = there ? own : 1e6f;
                const bool over = there && m_onWall[s] && own - comes * 1.5f < kOwnLeast;
                const bool tight = there && m_onWall[s] && share < kFoldLeast, off = over || (there && (m_onWall[s] ? share > kDrawnMost || d.y < -10.0f : share > 1.15f));
                m_strain[s]     = tight || off ? m_strain[s] + in.dt : 0.0f;
                if (over || m_strain[s] > kStrainWait || (hurryOn && pressed[s])) {
                    m_strain[s] = 0.0f;
                    m_onWall[s] = false;
                    m_waits[s]  = true;
                    m_retry[s]  = off ? m_time + 0.5f : 0.0f;
                    left        = true;
                    squeezed    = squeezed || !off;
                }
            }
            if (hurryOn) {
                m_pressFor = 0.0f;
            }
            if (left && (m_carry || (!m_onWall[0] && !m_onWall[1]))) {
                if (squeezed && !m_carry) {
                    Enter(State::kReach);
                } else {
                    m_ignoreUntil = m_time + 0.6f;
                    Release(m_carry ? State::kWalk : State::kIdle);
                }
            }
            // nothing left to be on: this thing is done with for now
            const bool empty = !m_carry && m_state != State::kIdle && !m_onWall[0] && !m_onWall[1] && (m_noSolid[0] || in.holdsPartner[0]) && (m_noSolid[1] || in.holdsPartner[1]);
            m_emptyFor       = empty ? m_emptyFor + in.dt : 0.0f;
            if (m_emptyFor > 0.8f) {
                m_emptyFor    = 0.0f;
                m_ignoreUntil = m_time + 2.0f;
                Release(State::kIdle);
            }
        } else {
            m_strain[0] = m_strain[1] = m_emptyFor = 0.0f;
        }
        if (!a_params.holdOn && !m_carry && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold)) {
            bool tooFar = false;
            for (int s = 0; s < 2; ++s) {
                const Vec3 d = hp[s] - sh[s];
                tooFar = tooFar || (m_onWall[s] && !m_step[s].on && (Len(d) > reach * 1.0f || d.y < -10.0f));   // the arm straight, or the hand well behind the shoulder
            }
            m_farFor = tooFar ? m_farFor + in.dt : 0.0f;
            if (m_farFor > 0.25f) {
                m_farFor      = 0.0f;
                m_ignoreUntil = m_time + 1.0f;
                Release(m_carry ? State::kWalk : State::kIdle);
            }
        } else {
            m_farFor = 0.0f;
        }
        // How far the body should come nearer or be pushed away by itself: as far as its arms are folded at what they can do. The
        // same for a wall, the face of a tall thing, bars and a table's top.
        m_driftOn = false;
        m_drift   = 0.0f;
        if (a_params.holdOn && knows && onIt && facing && (m_onWall[0] || m_onWall[1])) {
            Vec3 to   = body.DirToWorld(n * -1.0f);
            to.z      = 0.0f;
            float sum = 0.0f;
            int   on  = 0;
            for (int s = 0; s < 2; ++s) {
                if (m_onWall[s] && !m_step[s].on && !m_noSolid[s] && !in.holdsPartner[s]) {
                    const Vec3  d    = hp[s] - sh[s];
                    const float len  = reach * (kBraceRoom + (kFoldRoom + 0.02f - kBraceRoom) * m_driven), off = Len(d - n * Dot(d, n));
                    sum += -Dot(d, n) - (off < len ? std::sqrt(len * len - off * off) : 0.0f);
                    ++on;
                }
            }
            m_offOn       = on > 0 && !pinned ? m_offOn : 0;
            m_driftOn     = Len(to) > 0.3f;
            m_driftToward = m_driftOn ? Norm(to) : Vec3{};
            if (pinned) {
                m_drift = m_driven > 0.5f ? 10.0f : 0.0f;   // (until its body stops it)
            } else if (on > 0 && wantSpeed < 0.5f) {
                // (between two bars no ray stops a chest: they are held to it here)
                const float most = grip ? (edge - shY) - 15.0f : 1e9f;
                const float now = (std::min)(sum / static_cast<float>(on), most) + Dot(in.bumped, m_driftToward) / body.scale;
                // (its animation rocks it to and fro on its hands: what counts is where it stands between)
                // What it is carried in the meantime is known, and is not waited for: else it was brought in too far, and out again.
                const float went = Dot(in.velocity, m_driftToward) / body.scale * in.dt;
                m_off          = m_offOn == on ? m_off - went + (now - (m_off - went)) * EaseShare(0.035f, in.dt) : now;
                m_offOn        = on;
                const float is = m_off;
                m_drifting     = std::fabs(is) > (m_drifting ? 0.7f : 2.5f) && (is < 0.0f || m_driven > 0.1f);
                m_drift        = m_drifting ? is * body.scale : 0.0f;
            }
        }
        // Torn off three times within a few seconds, with nobody asking the body on: this animation throws it about too far for its
        // hands to stay on anything. They are left to the animation for a while instead of grasping again at every swing.
        const bool stood = before == State::kReach || before == State::kPress || before == State::kHold, stands = m_state == State::kReach || m_state == State::kPress || m_state == State::kHold;
        m_shaken       = (std::max)(m_shaken - in.dt / 5.0f, 0.0f);
        if (stood && !stands && wantSpeed < 0.5f && !m_pulled) {
            m_shaken += 1.0f;
            if (m_shaken > 2.0f) {
                m_shaken      = 0.0f;
                m_ignoreUntil = m_time + 20.0f;
            }
        }
        const float sinceState = m_time - m_stateT;

        // ── where the shoulders should be; the spine is asked first so it leads ──
        if (m_carry) {
            float want    = 0.0f;
            bool  carried = true;
            if (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold) {
                want = (std::min)(58.0f, reachHigh);
            } else if (m_state == State::kLean) {
                want = leanShoulder(topNow);
            } else if (m_state == State::kClimb) {
                bool nearlyUp = anyOnTop;
                for (int s = 0; s < 2; ++s) {
                    nearlyUp = nearlyUp || (m_step[s].on && body.ToBody(m_step[s].b).z > topNow - 1.0f && m_time - m_step[s].t0 > m_step[s].dur * 0.6f);
                }
                want = nearlyUp ? (std::min)(leanShoulder(topNow) + 2.0f, reachHigh) : m_walkSh + 13.0f;
            } else {
                // By the hands that are on the ground. One that holds a partner goes up with the shoulders: measured by it
                // the trunk would be raised without end.
                float aheadZ = 0.0f;
                carried      = !in.holdsPartner[0] || !in.holdsPartner[1];
                for (int s = 0; s < 2; ++s) {
                    if (in.holdsPartner[s]) {
                        continue;
                    }
                    aheadZ = (std::max)(aheadZ, (std::max)(hp[s].z, m_step[s].on ? body.ToBody(m_step[s].b).z : 0.0f));
                }
                want     = (std::min)(aheadZ - kWristUp + (std::min)(kDrop, m_clipDrop), 96.0f);  // never lifts a low pose just to walk
                m_walkSh = want;
            }
            // On its hands and driven hard the arms fold: the chest goes down between them, and dips at each hit.
            const bool  bears = carried && (m_state == State::kWalk || m_state == State::kLean) && (onTop[0] || onTop[1] || m_state == State::kWalk);
            const float low   = bears ? (std::max)(want - (std::max)(in.holdsPartner[0] ? -1e9f : hp[0].z, in.holdsPartner[1] ? -1e9f : hp[1].z) + kWristUp - reach * kSagFold, 0.0f) : 0.0f;
            m_dipSpeed += in.hit * 0.45f * m_driven;
            m_dipSpeed -= (110.0f * m_dip + 12.0f * m_dipSpeed) * in.dt;
            m_dip = std::clamp(m_dip + m_dipSpeed * in.dt, 0.0f, kDip);
            m_dipSpeed = m_dip <= 0.0f ? (std::max)(m_dipSpeed, 0.0f) : m_dip >= kDip ? (std::min)(m_dipSpeed, 0.0f) : m_dipSpeed;
            m_sag += std::clamp((std::min)(kSag * m_driven + m_dip, low) - m_sag, -40.0f * in.dt, 60.0f * in.dt);
            want -= m_sag;
            out.shoulderGoal = carried;   // (both hands on a partner: the trunk is the clip's)
            out.shoulderZ    = want;
            if (m_state == State::kHold) {  // straining against the wall
                const float f = m_time * 30.0f;
                out.shake     = 1.2f * std::sin(f * 1.9f) + 0.7f * std::sin(f * 3.1f);
            }
            const int stepping = m_step[0].on ? 0 : m_step[1].on ? 1 : -1;
            out.yaw  = stepping >= 0 ? -6.0f * kSign[stepping] : 0.0f;  // the reaching shoulder goes forward
            out.roll = stepping >= 0 ? 3.0f * kSign[stepping] : 0.0f;   // weight onto the planted hand
            out.tuck = m_state == State::kClimb && !anyOnTop ? 32.0f : 0.0f;  // chin in while the face is near the edge
        }

        // ── where each hand wants to be ──
        const float lead = std::clamp(speed, 0.0f, 60.0f) * kStepTime + kLead;
        const auto  floorAt = [&](float x, float y) {
            const auto h = a_world.Cast(body.ToWorld({ x, y, (std::max)(shZ, 20.0f) }), Vec3{ 0, 0, -1 }, ((std::max)(shZ, 20.0f) + 30.0f) * body.scale);
            return h.hit ? body.ToBody(h.point).z : 0.0f;
        };
        // Does a place suit this arm: 1 yes; 0 not from here, it may when the body comes nearer or turns; -1 no, the arm
        // would be pressed together. A free hand's arm reaches it without locking straight; no hand takes a place on
        // the other side of the chest; a flat face only near the hand's own side.
        const auto fitsArm = [&](int s, const Vec3& a_at) {
            const Vec3 d = a_at - sh[s];
            if (ownSide(s, a_at) < kOwnSide) {
                return 0;
            }
            if (m_carry) {
                return Len(d) > reach * 0.93f ? 0 : Len(d) < reach * kFoldTake ? -1 : 1;
            }
            if (Len(d) > reach * 0.95f || d.y < (grip ? -4.0f : pinned ? 0.0f : 3.0f) || (!grip && std::fabs(d.x) > reach * (pinned ? 0.75f : 0.6f))) {
                return 0;
            }
            return Len(d) < reach * (pinned ? 0.5f : kFoldTake) ? -1 : 1;
        };
        // A spot on the ground an arm can have: a body that lies low has the ground right under its shoulder, nearer than an arm folds,
        // and the hand went through it. It goes out ahead of the shoulder, or the way the animation has it, until the arm has room.
        const auto roomy = [&](int s, Vec3 a_at) {
            const float least = reach * 0.56f, d = Len(a_at - sh[s]);
            if (d >= least) {
                return a_at;
            }
            Vec3 out{ fb.clipHand[s].x - sh[s].x, fb.clipHand[s].y - sh[s].y, 0.0f };
            out             = Len(out) > 6.0f && out.y > 0.0f && kSign[s] * out.x > -2.0f ? Norm(out) : Norm(Vec3{ kSign[s] * 0.5f, 1.0f, 0.0f });
            const float high = a_at.z - sh[s].z, level = std::sqrt((std::max)(least * least - high * high, 1.0f));
            return Vec3{ sh[s].x + out.x * level, sh[s].y + out.y * level, a_at.z };
        };
        const int first = m_turn;
        for (int k = 0; k < 2 && m_state != State::kIdle && m_state != State::kOff; ++k) {
            const int s = k == 0 ? first : 1 - first, o = 1 - s;
            if (m_step[s].on || m_step[o].on) {
                continue;
            }
            const Vec3 p = body.ToBody(m_plant[s]);
            bool       have = false, wall = false, waits = false;
            Vec3       tgt;
            if (m_state == State::kClimb) {
                const Vec3 up{ m_sideX[s], edgeAt(m_sideX[s]) + 3.0f, topNow + kWristUp };
                if (p.z < topNow - 1.0f) {
                    const bool nearTop = Len(up - sh[s]) < reach * 0.97f;
                    if (nearTop && (onTop[o] || !anyOnTop)) {
                        tgt  = up;  // one hand at a time: the other one carries the weight
                        have = true;
                    } else if (!nearTop && (sh[s].y - p.y > kBehind || Len(p - sh[s]) > reach * 0.985f) && !onTop[o]) {
                        const float y = (std::min)(sh[s].y + lead, edge - 9.0f);
                        tgt  = { m_sideX[s], y, floorAt(m_sideX[s], y) + kWristUp };
                        have = true;
                    }
                } else if (sh[s].y - p.y > kBehind - 12.0f && allOnTop) {
                    tgt  = { m_sideX[s], sh[s].y + 16.0f, topNow + kWristUp };
                    have = true;
                }
            } else if (m_state == State::kWalk && in.holdsPartner[s]) {
                continue;
            } else if (m_state == State::kWalk) {
                // Hands walk whichever way the body travels: forward, backward or sideways. A hand left behind the
                // way of travel (or off to the side of its own shoulder) steps to a spot ahead of the shoulder along
                // that way; with the body at rest a hand far from under its shoulder steps home.
                Vec3 v = body.DirToBody(travel) * (1.0f / body.scale);
                v.z    = 0.0f;
                const float sp   = Len(v);
                const Vec3  way  = sp > 3.0f ? v * (1.0f / sp) : Vec3{ 0, 1, 0 };
                const Vec3  home{ m_sideX[s], sh[s].y, 0.0f };
                const Vec3  r{ p.x - home.x, p.y - home.y, 0.0f };
                const float behind = -Dot(r, way), aside = std::fabs(r.x * way.y - r.y * way.x);
                const bool  moving = sp > 3.0f, cramped = Len(p - sh[s]) < reach * 0.47f;
                // backward and sideways the arm has less room than forward: shorter steps
                const float room = way.y > 0.5f ? 1.0f : 0.6f;
                if (cramped) {
                    tgt  = roomy(s, { p.x, p.y, floorAt(p.x, p.y) + kWristUp });
                    have = Len(tgt - p) > 3.0f;
                } else if (moving ? (behind > kBehind * room || aside > 10.0f || Len(p - sh[s]) > reach * 0.985f)
                           : (m_stateT + 0.3f < m_time && (Len(Vec3{ r.x, r.y - 6.0f, 0.0f }) > 9.0f || Len(p - sh[s]) > reach * 0.985f) && std::fabs(speed) < 1.0f && Len(roomy(s, { home.x, home.y + 6.0f, p.z }) - p) > 5.0f)) {
                    const Vec3 to = moving ? home + way * ((std::clamp(sp, 0.0f, 60.0f) * kStepTime + kLead) * room) : home + Vec3{ 0, 6.0f, 0 };
                    tgt  = roomy(s, { to.x, to.y, floorAt(to.x, to.y) + kWristUp });
                    have = true;
                }
            } else if (m_state == State::kLean) {
                const Vec3 want{ kSign[s] * 9.0f, sh[s].y + 21.0f, topNow + 3.5f };  // forearms down, hands a little inward
                if (Len(want - p) > 5.0f && sinceState < 40.0f / 30.0f) {
                    tgt  = want;
                    have = true;
                }
            } else if (m_state == State::kReach && !m_onWall[s] && m_time >= m_retry[s] && in.holdsPartner[s]) {
                m_noSolid[s] = true;   // counted as "no place for this hand": the other hand decides
                m_waits[s]   = true;   // its place (its own bar of the pair) stays its own: it takes it when it comes free
                m_retry[s]   = m_time + 0.4f;
            } else if ((m_state == State::kReach || (!m_carry && m_waits[s] && !in.holdsPartner[s] && (m_state == State::kPress || m_state == State::kHold))) &&
                       !m_onWall[s] && m_time >= m_retry[s]) {
                wall = true;
                if (grip && !m_gripOk[s]) {
                    // no bar within this arm's range: this hand stays with the clip, the other one grips
                } else if (grip) {  // bar in the palm, palm turned inward, thumb up
                    // Its own bar first, then the others from the nearest on; at its own height first, then higher or
                    // lower (a bar close to the shoulder is taken where the arm is not pressed together). Where the
                    // bar is now, not where it was when it was first seen: the body may have been carried since.
                    std::vector<int> order;
                    for (int i = 0; i < static_cast<int>(env.bars.size()); ++i) {
                        if (i != m_gripI[1 - s] || in.holdsPartner[1 - s] || !m_gripOk[1 - s]) {
                            order.push_back(i);
                        }
                    }
                    const auto away = [&](int i) { return i == m_gripI[s] ? -1.0f : std::fabs(body.ToBody(env.bars[static_cast<std::size_t>(i)].point).x - sh[s].x); };
                    std::sort(order.begin(), order.end(), [&](int a, int b) { return away(a) < away(b); });
                    for (std::size_t k = 0; k < order.size() && k < 4 && !have; ++k) {
                        const Vec3 bar = body.ToBody(env.bars[static_cast<std::size_t>(order[k])].point);
                        for (const float up : { 0.0f, 9.0f, -9.0f, 17.0f, -18.0f }) {
                            const Vec3 at = onBar(s, bar) + Vec3{ 0, 0, up };
                            const int  ok = fitsArm(s, at);
                            if (ok != 1) {
                                waits = waits || ok == 0;
                                continue;
                            }
                            // (off its usual height: is there bar at all)
                            if (up != 0.0f && !a_world.Cast(body.ToWorld({ bar.x, bar.y - 10.0f, at.z }), body.forward, 22.0f * body.scale).hit) {
                                continue;
                            }
                            tgt        = at;
                            have       = true;
                            m_gripI[s] = order[k];
                            break;
                        }
                    }
                    m_palm[s]    = body.DirToWorld({ -kSign[s], 0, 0 });
                    m_fingers[s] = body.DirToWorld({ 0, 1, 0 });
                } else if (m_behaviour == Behaviour::kProp) {  // palms flat on the top, just past its edge; further in when that is too near
                    constexpr float tries[][2] = { { 0, 6 }, { 0, 14 }, { 5, 6 }, { 8, 14 }, { 0, 22 }, { 10, 22 } };
                    for (const auto& t : tries) {
                        const float x = m_sideX[s] + t[0] * kSign[s], y = edgeAt(x) + t[1];
                        const auto  h = a_world.Cast(body.ToWorld({ x, y, topNow + 25.0f }), Vec3{ 0, 0, -1 }, 45.0f * body.scale);
                        if (!h.hit || std::fabs(body.ToBody(h.point).z - topNow) >= 12.0f) {
                            continue;
                        }
                        const Vec3 at{ x, y, body.ToBody(h.point).z + kWristUp };
                        const int  ok = fitsArm(s, at);
                        waits         = waits || ok == 0;
                        if (ok == 1) {
                            tgt          = at;
                            m_palm[s]    = { 0, 0, -1 };
                            m_fingers[s] = body.DirToWorld({ 0, 1, 0 });
                            have         = true;
                            break;
                        }
                    }
                } else {
                    // a wall or a tall top's face: the palm goes where this hand's own ray finds something solid.
                    // Straight ahead first, then a little to each side and up or down: a hand never braces on air.
                    float z = sh[s].z + (s == 0 ? 7.0f : 0.0f);
                    if (env.kind == Ahead::kTop) {
                        z = (std::min)(z, topNow - 7.0f);  // palms stay on the face, below the top's edge
                    }
                    const Vec3  into = Norm(Vec3{ -env.faceNormal.x, -env.faceNormal.y, 0.0f });
                    // (the last ones are for a body close to it: wide, high or low, so that the arm is not pressed together)
                    constexpr float tries[][2] = { { 0, 0 }, { 5, 0 }, { -5, 0 }, { 0, -7 }, { 0, 7 }, { 10, 0 }, { -10, 0 }, { 5, -7 }, { -5, -7 }, { 8, 12 }, { 14, 6 }, { 4, 18 }, { 12, 16 }, { 8, -14 }, { 14, -8 } };
                    // against the wall: flat beside the shoulders, elbows out, where a body pushes itself off from
                    constexpr float flat[][2] = { { 14, 4 }, { 12, 12 }, { 16, -4 }, { 9, 18 }, { 18, 8 }, { 14, -12 }, { 5, 22 }, { 10, -18 } };
                    std::vector<std::array<float, 2>> spots;
                    for (const auto& t : flat) {
                        if (pinned) {
                            spots.push_back({ t[0], t[1] - (s == 0 ? 7.0f : 0.0f) });
                        }
                    }
                    for (const auto& t : tries) {
                        spots.push_back({ t[0], t[1] });
                    }
                    for (const auto& t : spots) {
                        if (env.kind == Ahead::kTop && z + t[1] > topNow - 5.0f) {
                            continue;
                        }
                        const float x      = m_sideX[s] + t[0] * kSign[s];
                        const float expect = edgeAt(x) - (sh[s].y - 4.0f);
                        const auto  h      = a_world.Cast(body.ToWorld({ x, sh[s].y - 4.0f, z + t[1] }), into, (expect + 25.0f) * body.scale);
                        if (!h.hit || std::fabs(h.dist / body.scale - expect) > 20.0f) {
                            continue;
                        }
                        Vec3 hn{ h.normal.x, h.normal.y, 0.0f };
                        hn = Len(hn) > 0.5f && Dot(Norm(hn), into) < -0.3f ? Norm(hn) : into * -1.0f;
                        const Vec3 at = body.ToBody(h.point + hn * (kWristUp * body.scale));
                        if (const int ok = fitsArm(s, at); ok != 1) {
                            waits = waits || ok == 0;
                            continue;
                        }
                        tgt          = at;
                        m_palm[s]    = hn * -1.0f;
                        m_fingers[s] = { 0, 0, 1 };
                        have         = true;
                        break;
                    }
                }
                if (!have && waits) {
                    m_retry[s] = m_time + 0.25f;   // not now: it tries again as the body comes nearer
                } else if (!have) {
                    if (!m_noSolid[s]) {
                        ++m_air;
                    }
                    m_noSolid[s] = true;
                    m_retry[s]   = m_time + 0.4f;
                }
            }
            if (have && !wall) {   // a step along the floor or a top stays on the hand's own side too
                const float over = kOwnSide - ownSide(s, tgt);
                const Vec3  out  = Vec3{ chestLine.x, chestLine.y, 0.0f } * kSign[s];
                tgt              = over > 0.0f && Len(out) > 0.5f ? tgt + out * (over / Dot(out, out)) : tgt;
            }
            if (have && Len(tgt - p) > 3.0f) {
                if (wall) {
                    m_onWall[s]  = true;
                    m_noSolid[s] = false;
                }
                StartStep(s, tgt, body, m_state == State::kLean);
                m_turn = o;
            }
        }

        // Against the wall it tries to push itself off, for a second out of every three: the shoulders work, the hands hold.
        if (pinned && (OnIt(0) || OnIt(1))) {
            const float work = (std::max)(0.0f, std::sin(m_time * 2.0f * kPi / 3.0f));
            out.yaw += 3.0f * work * std::sin(m_time * 8.0f);
            out.roll += 2.0f * work * std::sin(m_time * 6.3f + 0.7f);
        }

        // ── the command ──
        for (int s = 0; s < 2; ++s) {
            HandCommand& hc = out.hand[s];
            // the body has risen off the ground its hand is on: the hand is the animation's until it comes down again
            const bool outOf = m_carry && !m_onWall[s] && !m_step[s].on && Len(hp[s] - sh[s]) > reach * 1.01f;
            // (or lies on its side, or is twisted, so that the hand is under the other half of it: the same, a little later)
            const bool wrong = m_carry && !m_onWall[s] && !m_step[s].on && ownSide(s, hp[s]) < -2.0f;
            m_outOf[s]       = outOf || (wrong && m_outOf[s] >= 0.05f) ? m_outOf[s] + in.dt : wrong ? m_outOf[s] + in.dt * 0.12f : (std::max)((std::min)(m_outOf[s], 0.3f) - in.dt, 0.0f);
            hc.drive        = (m_carry ? (!m_noSolid[s] || !m_onWall[s]) && m_outOf[s] < 0.05f : (m_onWall[s] && !m_noSolid[s])) && !in.holdsPartner[s];
            if (m_behaviour == Behaviour::kBrace && m_onWall[s] && facing) {   // on its way it does not come through the wall, wherever the animation had it
                const float before = Dot(hp[s] - P, n);
                hp[s]              = hp[s] + n * (before > -40.0f ? (std::max)(3.0f - before, 0.0f) : 0.0f);
            }
            hc.target       = body.ToWorld(hp[s]);
            hc.free         = m_step[s].on;
            hc.ownSide      = true;
            hc.most         = m_carry ? 0.999f : 0.975f;
            hc.pole         = m_state == State::kLean ? Vec3{ kSign[s], -0.45f, 0.1f }
                              : m_state == State::kPress || m_state == State::kHold ? Vec3{ kSign[s], -0.3f, -0.5f }
                              : Vec3{ kSign[s], -0.7f, -0.25f };
            if (m_behaviour == Behaviour::kProp && (m_state == State::kReach || m_state == State::kPress || m_state == State::kHold)) {
                // bent low over it the elbows go out and up, not down through the top
                const float high = std::clamp((sh[s].z - topNow) / (reach * 0.6f), 0.0f, 1.0f);
                hc.pole          = { kSign[s], -0.3f, 0.7f - 1.2f * high };
            }
            if (m_onWall[s]) {
                hc.rot      = HandRot::kFacing;
                hc.palm     = m_palm[s];
                hc.fingers  = m_fingers[s];
                hc.rotBlend = m_step[s].on ? Smooth((m_time - m_step[s].t0) / (std::max)(m_step[s].dur, 1e-3f)) : 1.0f;
                hc.curl     = grip && !m_step[s].on ? 1.0f : 0.0f;  // fingers close once the bar is in the palm
            }
            m_lastShoulder[s] = sh[s];
        }
        m_haveShoulder = true;
        out.active     = m_state != State::kIdle && m_state != State::kOff;
    }
}

#pragma once

#include "core/Rig.h"
#include "core/Scan.h"

// A body on its back comes to rest against what is behind its head: a wall, a bed's head, the side of a bed. The
// hips stay where the clip has them (and are not turned when they are joined to a partner); the trunk is raised
// about them until the upper back and the head lie on the thing. How far depends on how near the hips are: far off
// nothing happens, and as the scene is carried closer the back slides up the face, so a body pushed back against a
// wall ends up sitting against it.
//
// A partner in the way goes with it. One leaning over the body is raised too, until its chest and head are clear of
// the rising trunk; one sitting too far up is moved down toward the lap as well. What each partner must do is
// given back (YieldOf) for whoever drives that partner to apply. Only a partner that may not move (a joined head or
// hand, or joined hips that would have to shift) holds the raise back. The back follows the partner up: it rises no
// further than where the partner is posed now lets it, so one that is slow, or cannot get as far as asked, is not
// run through.
//
// Runs after the brain and only when the brain has left the trunk and the hands alone. No game types.
namespace PFA::Core
{
    class BackRest
    {
    public:
        static constexpr int kPartners = 4;
        struct Partner
        {
            Vec3 hips, chest, head;   // world: pelvis bone, between the shoulders, head bone, as its clip has them (before any giving way)
            bool free = true;         // its trunk may be moved (no joined head or hand)
            bool hipsFree = true;     // its hips may be moved (not joined to anyone's)
            bool posed = false;       // the next three are given
            Vec3 nowHips, nowChest, nowHead;   // world: the same three as its solver last left them
        };
        struct Yield
        {
            float raise = 0.0f;   // degrees its trunk rises (Command::raise)
            Vec3  toward;         // world, unit: the way its shoulders go by that (Command::raiseDir)
            Vec3  shift;          // world: its hips go by this (to Command::shift, in its own body frame)
        };
        struct Input
        {
            const Feedback* feedback = nullptr;
            float           dt = 0.0f;
            IWorld*         world = nullptr;
            const struct Partner* partners = nullptr;
            int                   partnerCount = 0;
            bool                  trunkHeld = false;   // a joined head or hand keeps this trunk the clip's: no raise, nothing asked of anyone; Room() still holds
        };
        // Why the back is where it is, for the log.
        enum class Why : std::uint8_t
        {
            kNotLooked,   // the brain has the body (its hands or shoulders are driven)
            kNotOnBack,   // it does not lie on its back: nothing to raise
            kNothing,     // nothing like a face behind its head (Rays, Spread)
            kFar,         // a face, but the head does not reach it yet (Away, Reach)
            kPartner,     // a partner that cannot give way is over it
            kJoined,      // its head or a hand is joined to a partner: its trunk stays the clip's
            kMoment,      // found, not yet for a quarter of a second
            kUp,          // raised
        };
        void Reset() { *this = {}; }
        void Update(const Input& a_in, Command& a_cmd);
        [[nodiscard]] Why   Reason() const { return m_why; }
        [[nodiscard]] int   Rays() const { return m_hits; }       // of kRays level rays behind its head, how many met something upright ...
        [[nodiscard]] float Spread() const { return m_spread; }   // ... and how far apart, along the way, they met it
        [[nodiscard]] float Reach() const { return m_reach; }     // from its hips to the top of its head
        [[nodiscard]] Vec3  Behind() const { return m_behind; }   // world, unit, level: from its hips toward its head
        [[nodiscard]] float Neck() const { return m_neck; }       // degrees its head is brought up for what the trunk cannot give
        static constexpr int kRays = 6;
        // Applies what a partner's back rest asks of this body to its command (after its own brain, gait and back
        // rest; before Core::Hold, which takes it out again where a join forbids it).
        static void GiveWay(const Yield& a_yield, const Feedback& a_feedback, Command& a_cmd);
        [[nodiscard]] bool  On() const { return m_raise > 0.5f; }
        [[nodiscard]] float Raise() const { return m_raise; }     // degrees asked of the trunk
        [[nodiscard]] float Asked() const { return m_asked; }     // ... and what the face found this frame would ask, before it has been there long enough
        [[nodiscard]] float Away() const { return m_away; }       // units from the hips to the face behind (0: none seen)
        [[nodiscard]] bool  Held() const { return m_held; }       // a partner that cannot give way holds the raise back
        [[nodiscard]] bool  Waits() const { return m_waits; }     // the back waits for a partner that is still on its way out
        // What partner a_index (of the input's list) must do to be out of the way of the rising trunk.
        [[nodiscard]] Yield YieldOf(int a_index) const { return a_index >= 0 && a_index < kPartners ? m_yield[a_index] : Yield{}; }
        // Units the hips may still be carried toward the face before the head or the back, as they are now, meet it
        // (0 or less: they have). Whatever carries the scene stops there and waits for the back to rise; when it can
        // rise no more, that is as near as this body comes. Large when there is no face.
        [[nodiscard]] float Room() const { return m_room; }
        [[nodiscard]] Vec3  Toward() const { return m_toward; }   // world, unit, level: from the hips to the face
        // Units the hips may still be let down beside the thing the trunk lies over (a body got off a bed onto the
        // floor) before the back, as it is now, meets the corner. Whatever lets the scene down goes no faster than
        // this, and gives up if it stays at nothing. Large: no corner under the trunk.
        [[nodiscard]] float Drop() const { return m_drop; }

    private:
        float         Find(const Input& a_in);
        float         m_look = 0.0f, m_raise = 0.0f, m_away = 0.0f, m_room = 1e6f, m_allowed = 0.0f, m_lies = 0.0f, m_short = 0.0f, m_drop = 1e6f;
        bool          m_held = false, m_waits = false, m_was = false;
        // A face is leant on once it has been there for a quarter of a second: in the game a face came and went
        // within a few frames as the clip rocked the body past the corner of a crate, and the back twitched.
        static constexpr float kSteady = 0.25f;
        static constexpr float kKeepFace = 0.4f;   // ... and is kept this long after it was last found
        float         m_steady = 0.0f, m_asked = 0.0f, m_gone = 0.0f;
        Why           m_why = Why::kNotLooked;
        int           m_hits = 0;
        float         m_spread = 0.0f, m_reach = 0.0f, m_neck = 0.0f;
        Vec3          m_behind;
        bool          m_onBack = false;
        bool          m_corner = false;   // what is asked is for a corner the body is let down beside
        Vec3          m_toward;
        Yield         m_yield[kPartners], m_found[kPartners];
        Vec3          m_seen[kPartners][3];          // body frame: each partner's hips, chest and head as posed, evened out
        bool          m_seenOn[kPartners] = {};
        float         m_more[kPartners] = {}, m_upTo[kPartners] = {};   // degrees asked over the reckoning; the most this partner may be raised
        int           m_blocker = -1;                // the partner the back waits for
        PostureLimits m_limits;
        std::uint32_t m_seq = 0x40000000u;
    };
}

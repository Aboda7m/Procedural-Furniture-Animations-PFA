#include "game/Rays.h"

#include <bit>
#include <format>
#include <string>

namespace PFA::Game
{
    RayHit CastRay(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, RE::COL_LAYER a_layer)
    {
        RayHit h;
        auto*  world = a_cell ? a_cell->GetbhkWorld() : nullptr;
        if (!world) {
            return h;
        }
        RE::bhkPickData pick;
        const float     s = RE::bhkWorld::GetWorldScale();
        pick.rayInput.from                        = RE::hkVector4(a_from.x * s, a_from.y * s, a_from.z * s, 0.0f);
        pick.rayInput.to                          = RE::hkVector4(a_to.x * s, a_to.y * s, a_to.z * s, 0.0f);
        pick.rayInput.enableShapeCollectionFilter = false;
        pick.rayInput.filterInfo                  = std::bit_cast<decltype(pick.rayInput.filterInfo)>(static_cast<std::uint32_t>(a_layer));
        RE::BSReadLockGuard lock(world->worldLock);
        world->PickObject(pick);
        if (!pick.rayOutput.HasHit() || !pick.rayOutput.rootCollidable) {
            return h;
        }
        h.hit      = true;
        h.fraction = pick.rayOutput.hitFraction;
        h.point    = a_from + (a_to - a_from) * h.fraction;
        alignas(16) float n[4];
        _mm_store_ps(n, pick.rayOutput.normal.quad);
        h.normal = { n[0], n[1], n[2] };
        if (const float l = h.normal.Length(); l > 1e-4f) {
            h.normal = h.normal / l;
        }
        h.layer = pick.rayOutput.rootCollidable->GetCollisionLayer();
        h.ref   = RE::TESHavokUtilities::FindCollidableRef(*pick.rayOutput.rootCollidable);
        return h;
    }

    HitKind Classify(const RayHit& a_hit)
    {
        using L = RE::COL_LAYER;
        if (!a_hit.hit) {
            return HitKind::kNone;
        }
        if (a_hit.ref && a_hit.ref->As<RE::Actor>()) {
            return HitKind::kActor;
        }
        switch (a_hit.layer) {
        case L::kBiped:
        case L::kCharController:
        case L::kDeadBip:
        case L::kBipedNoCC:
            return HitKind::kActor;
        case L::kClutter:
        case L::kWeapon:
        case L::kProjectile:
        case L::kDebrisSmall:
        case L::kShellCasting:
        case L::kTransparentSmallAnim:
            return HitKind::kClutter;
        case L::kWater:
        case L::kTrigger:
        case L::kNonCollidable:
        case L::kAcousticSpace:
        case L::kActorZone:
        case L::kProjectileZone:
        case L::kGasTrap:
        case L::kCloudTrap:
        case L::kSpell:
        case L::kPortal:
        case L::kCameraSphere:
        case L::kCamera:
        case L::kDoorDetection:
        case L::kConeProjectile:
        case L::kAvoidBox:
        case L::kStairHelper:
            return HitKind::kNone;
        default:
            return HitKind::kSolid;  // static, anim static, props, clutter large, trees, terrain, ground, collision box...
        }
    }

    const char* ToString(HitKind a_kind)
    {
        switch (a_kind) {
        case HitKind::kSolid:
            return "solid";
        case HitKind::kClutter:
            return "clutter";
        case HitKind::kActor:
            return "actor";
        default:
            return "nothing";
        }
    }

    RayHit CastRayOn(RE::TESObjectCELL* a_cell, const RE::NiPoint3& a_from, const RE::NiPoint3& a_to, const RE::TESObjectREFR* a_focus,
        int a_skips, RE::COL_LAYER a_layer)
    {
        RE::NiPoint3 from = a_from;
        const auto   dir  = a_to - a_from;
        const float  len  = dir.Length();
        if (len < 1e-3f) {
            return {};
        }
        const auto unit = dir / len;
        for (int i = 0; i <= a_skips; ++i) {
            auto h = CastRay(a_cell, from, a_to, a_layer);
            if (!h.hit) {
                return {};
            }
            if (!a_focus || h.ref == a_focus) {
                h.fraction = (h.point - a_from).Length() / len;  // along the whole ray
                return h;
            }
            from = h.point + unit * 2.0f;  // past the other object
            if ((from - a_from).Length() >= len) {
                return {};
            }
        }
        return {};
    }

    std::string Describe(const RE::TESObjectREFR* a_ref)
    {
        if (!a_ref) {
            return "(no object)";
        }
        const auto* base = a_ref->GetBaseObject();
        const char* name = a_ref->GetName();
        std::string type = base ? std::string(RE::FormTypeToString(base->GetFormType())) : std::string("?");
        std::string edid = base && base->GetFormEditorID() ? base->GetFormEditorID() : "";
        return std::format("'{}'{} [{:08X}] ({})", name && *name ? name : "", edid.empty() ? "" : " " + edid, a_ref->GetFormID(), type);
    }
}

// Skyrim17.h: what the library of the Skyrim 1.7 build names otherwise, in one place.
//
// Included by pch.h, after every RE / SKSE header, only when PFA_SKYRIM_17 is defined: by build-1.7/xmake.lua alone. The 1.6 build
// never sees it. One source tree, written against CommonLibSSE-NG; the 1.7 DLL compiles the same files against CommonLibSSE-GG
// (Address Library format 5, the layouts of 1.7.99 and 1.7.104). When the 1.7 build alone stops at an unknown RE:: name, the fix is here.
// Which game a DLL runs on: Plugin::ForThisGame (plugin.h).
#pragma once

#if !PFA_SKYRIM_17
#	error "compat/Skyrim17.h is for the Skyrim 1.7 build only (build-1.7/xmake.lua)"
#endif

// The library declares one virtual too many in TESObjectREFR (Unk_8C, a Skyrim VR slot) for SE / AE: every later one, in Actor and
// PlayerCharacter too, would call its neighbour. build_1.7.ps1 corrects the header and defines this name in it.
#ifndef PFA_FIXED_REFR_VTABLE
#	error "lib/commonlibsse-gg is not corrected: build with build_1.7.bat, not with xmake alone"
#endif

namespace RE
{
	// Renamed to SendHUDMessage::ShowHUDMessage (the same function of the game).
	inline void DebugNotification(const char* a_notification, const char* a_soundToPlay = nullptr, bool a_cancelIfAlreadyQueued = true)
	{
		SendHUDMessage::ShowHUDMessage(a_notification, a_soundToPlay, a_cancelIfAlreadyQueued);
	}
}

#define kCamera kCameraPick   // COL_LAYER 39

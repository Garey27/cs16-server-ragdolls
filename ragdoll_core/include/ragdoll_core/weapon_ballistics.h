#pragma once

#include "ragdoll_core/types.h"
#include <algorithm>

namespace ragdoll {

struct WeaponBallistics {
    float totalImpulseNs = 32.0f;
    float perPelletNs = 32.0f;
    float torsoCarryRatio = 0.15f;
    float euphoriaShotForce = 220.0f;
    const char* euphoriaWeaponSet = "POWERFUL_WEAPON";
    float bulletSpeedDeltaHl = 220.0f;
    bool heavyImpact = false;
};

inline WeaponBallistics ComputeWeaponBallistics(const RagdollHitInfo& hit) {
    WeaponBallistics wb{};
    const float dmg = std::max(0.0f, hit.damage);
    const int32_t pellets = std::clamp(hit.pelletCount, 1, 9);

    switch (hit.weaponId) {
        // Light pistols, knife & micro-SMGs
        case kWpnKnife:
        case kWpnGlock:
        case kWpnGlock18:
        case kWpnTmp:
        case kWpnMac10:
        case kWpnElite:
        case kWpnFiveSeven:
            wb.totalImpulseNs = 16.0f + std::clamp(dmg, 10.0f, 45.0f) * 0.10f;
            wb.perPelletNs = wb.totalImpulseNs;
            wb.torsoCarryRatio = 0.0f;
            wb.euphoriaShotForce = 120.0f;
            wb.euphoriaWeaponSet = "PISTOL_WEAPON";
            wb.bulletSpeedDeltaHl = 115.0f;
            wb.heavyImpact = false;
            break;

        // Standard pistols & SMGs
        case kWpnUsp:
        case kWpnP228:
        case kWpnMp5N:
        case kWpnUmp45:
        case kWpnP90:
            wb.totalImpulseNs = 22.0f + std::clamp(dmg, 15.0f, 60.0f) * 0.12f;
            wb.perPelletNs = wb.totalImpulseNs;
            wb.torsoCarryRatio = 0.08f;
            wb.euphoriaShotForce = 170.0f;
            wb.euphoriaWeaponSet = "SMG_WEAPON";
            wb.bulletSpeedDeltaHl = 170.0f;
            wb.heavyImpact = false;
            break;

        // Assault rifles
        case kWpnFamas:
        case kWpnGalil:
        case kWpnM4A1:
        case kWpnAug:
        case kWpnSg552:
        case kWpnAk47: {
            const bool isAk = (hit.weaponId == kWpnAk47);
            wb.totalImpulseNs = (isAk ? 42.0f : 36.0f) + std::clamp(dmg, 20.0f, 90.0f) * 0.12f;
            wb.perPelletNs = wb.totalImpulseNs;
            wb.torsoCarryRatio = 0.24f;
            wb.euphoriaShotForce = isAk ? 260.0f : 240.0f;
            wb.euphoriaWeaponSet = "POWERFUL_WEAPON";
            wb.bulletSpeedDeltaHl = isAk ? 275.0f : 245.0f;
            wb.heavyImpact = false;
            break;
        }

        // Heavy caliber pistols, auto-snipers, scout & machinegun
        case kWpnDeagle:
        case kWpnScout:
        case kWpnSg550:
        case kWpnG3Sg1:
        case kWpnM249:
            wb.totalImpulseNs = 54.0f + std::clamp(dmg, 30.0f, 120.0f) * 0.12f;
            wb.perPelletNs = wb.totalImpulseNs;
            wb.torsoCarryRatio = 0.38f;
            wb.euphoriaShotForce = 320.0f;
            wb.euphoriaWeaponSet = (hit.weaponId == kWpnM249) ? "POWERFUL_WEAPON" : "SNIPER_RIFLE";
            wb.bulletSpeedDeltaHl = 350.0f;
            wb.heavyImpact = true;
            break;

        // Magnum sniper (AWP)
        case kWpnAwp:
            wb.totalImpulseNs = 88.0f;
            wb.perPelletNs = 88.0f;
            wb.torsoCarryRatio = 0.50f;
            wb.euphoriaShotForce = 430.0f;
            wb.euphoriaWeaponSet = "SNIPER_RIFLE";
            wb.bulletSpeedDeltaHl = 510.0f;
            wb.heavyImpact = true;
            break;

        // Shotguns (M3 & XM1014) scaled by actual hit pellets
        case kWpnM3:
        case kWpnXm1014: {
            const float pelBase = (hit.weaponId == kWpnM3) ? 17.5f : 15.5f;
            wb.totalImpulseNs = std::clamp(18.0f + static_cast<float>(pellets) * pelBase * 0.85f, 24.0f, 96.0f);
            wb.perPelletNs = wb.totalImpulseNs / static_cast<float>(pellets);
            wb.torsoCarryRatio = 0.45f;
            wb.euphoriaShotForce = std::clamp(200.0f + static_cast<float>(pellets) * 28.0f, 220.0f, 440.0f);
            wb.euphoriaWeaponSet = "POWERFUL_WEAPON";
            wb.bulletSpeedDeltaHl = std::clamp(150.0f + static_cast<float>(pellets) * 46.0f, 175.0f, 520.0f);
            wb.heavyImpact = (pellets >= 3);
            break;
        }

        // Unknown / custom weapon fallback inferred from damage & pelletCount
        default:
            if (pellets >= 3) {
                wb.totalImpulseNs = std::clamp(18.0f + static_cast<float>(pellets) * 14.0f, 24.0f, 92.0f);
                wb.perPelletNs = wb.totalImpulseNs / static_cast<float>(pellets);
                wb.torsoCarryRatio = 0.42f;
                wb.euphoriaShotForce = std::clamp(200.0f + static_cast<float>(pellets) * 26.0f, 220.0f, 420.0f);
                wb.euphoriaWeaponSet = "POWERFUL_WEAPON";
                wb.bulletSpeedDeltaHl = std::clamp(150.0f + static_cast<float>(pellets) * 42.0f, 175.0f, 490.0f);
                wb.heavyImpact = true;
            } else if (dmg >= 95.0f) {
                wb.totalImpulseNs = 84.0f;
                wb.perPelletNs = 84.0f;
                wb.torsoCarryRatio = 0.48f;
                wb.euphoriaShotForce = 420.0f;
                wb.euphoriaWeaponSet = "SNIPER_RIFLE";
                wb.bulletSpeedDeltaHl = 480.0f;
                wb.heavyImpact = true;
            } else if (dmg >= 60.0f) {
                wb.totalImpulseNs = 56.0f;
                wb.perPelletNs = 56.0f;
                wb.torsoCarryRatio = 0.35f;
                wb.euphoriaShotForce = 310.0f;
                wb.euphoriaWeaponSet = "SNIPER_RIFLE";
                wb.bulletSpeedDeltaHl = 340.0f;
                wb.heavyImpact = true;
            } else if (dmg >= 32.0f) {
                wb.totalImpulseNs = 38.0f;
                wb.perPelletNs = 38.0f;
                wb.torsoCarryRatio = 0.22f;
                wb.euphoriaShotForce = 240.0f;
                wb.euphoriaWeaponSet = "POWERFUL_WEAPON";
                wb.bulletSpeedDeltaHl = 245.0f;
                wb.heavyImpact = false;
            } else {
                wb.totalImpulseNs = 19.0f;
                wb.perPelletNs = 19.0f;
                wb.torsoCarryRatio = 0.05f;
                wb.euphoriaShotForce = 140.0f;
                wb.euphoriaWeaponSet = "PISTOL_WEAPON";
                wb.bulletSpeedDeltaHl = 140.0f;
                wb.heavyImpact = false;
            }
            break;
    }

    const float impScale = std::clamp(hit.impulseScale, 0.0f, 3.0f);
    wb.totalImpulseNs *= impScale;
    wb.perPelletNs *= impScale;
    wb.bulletSpeedDeltaHl *= impScale;
    wb.euphoriaShotForce = std::clamp(wb.euphoriaShotForce * std::max(0.25f, impScale), 55.0f, 500.0f);
    return wb;
}

} // namespace ragdoll

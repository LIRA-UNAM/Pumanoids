#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace goalkeeper {

enum class Decision {
    Find,
    Recover,
    BlockShot,
    Retreat,
    Chase,
    Adjust,
    Kick,
};

struct DecisionContext {
    // Only act on incoming shots backed by a recent direct local observation,
    // or a high-confidence teammate-assisted shot when the goalkeeper is blind.
    bool incomingShot = false;
    bool recentDirectObservation = false;
    bool teamAssistedShot = false;

    bool trustworthyBallPosition = false;
    bool directBallDetected = false;
    bool recentBehindBall = false;
    bool recentCloseBallLoss = false;
    bool closeBall = false;
    bool alignedForKick = false;

    bool mayClaimBall = false;
    bool postBlockClearance = false;
    bool approachingBallPending = false;
    bool requireTeamLead = true;
    bool teamLead = false;
    bool autonomousNoComm = false; // true when no teammates are reachable
    bool guardOnlyMode = false;    // true when goalkeeper.mode == "guard"
    bool wasChasing = false;

    double ballRange = std::numeric_limits<double>::infinity();
    double chaseThreshold = 1.1;
};

struct DecisionOutput {
    Decision decision = Decision::Find;
    std::string reason = "ball_unknown";
};

inline const char *decisionToString(Decision decision)
{
    switch (decision) {
        case Decision::Find: return "find";
        case Decision::Recover: return "recover";
        case Decision::BlockShot: return "block_shot";
        case Decision::Retreat: return "retreat";
        case Decision::Chase: return "chase";
        case Decision::Adjust: return "adjust";
        case Decision::Kick: return "kick";
    }
    return "find";
}

inline DecisionOutput decide(const DecisionContext &ctx)
{
    if (ctx.incomingShot &&
        ctx.recentDirectObservation &&
        !ctx.recentBehindBall) {
        return {Decision::BlockShot, "incoming_shot"};
    }
    if (!ctx.directBallDetected &&
        ctx.teamAssistedShot &&
        !ctx.recentBehindBall) {
        return {Decision::BlockShot, "team_assisted_shot"};
    }

    if (ctx.recentBehindBall) {
        return {Decision::Recover, "rear_ball_recovery"};
    }
    if (ctx.recentCloseBallLoss) {
        return {Decision::Recover, "close_ball_loss_recovery"};
    }

    if (!ctx.trustworthyBallPosition) {
        return {Decision::Find, "ball_unknown"};
    }

    if (ctx.guardOnlyMode) {
        return {Decision::Retreat, "guard_mode_defend"};
    }

    // Local memory or teammate-only reports guide head attention and line coverage,
    // never leaving the goal mouth to chase or kick without live direct detection.
    if (!ctx.directBallDetected) {
        return {Decision::Retreat, "no_direct_vision"};
    }

    // Close-control clearance takes priority over cooperation/retreat so a ball
    // at the goalkeeper's feet is cleared immediately.
    if (ctx.closeBall) {
        return ctx.alignedForKick
            ? DecisionOutput{Decision::Kick, "close_control_kick"}
            : DecisionOutput{Decision::Adjust, "close_control_adjust"};
    }

    // Avoid rushing out into chase while a newly detected or incoming ball is still
    // accumulating samples for shot prediction (keeps goalkeeper ready for lateral block).
    if (ctx.approachingBallPending) {
        return {Decision::Retreat, "awaiting_shot_confirmation"};
    }

    // When communication with all teammates is lost, the goalkeeper stays autonomous
    // and can still claim balls inside its defensive claim zone.
    const bool effectiveTeamLead = ctx.autonomousNoComm || ctx.teamLead;
    const bool ownershipAllowed =
        ctx.postBlockClearance ||
        (ctx.mayClaimBall && (!ctx.requireTeamLead || effectiveTeamLead));
    if (!ownershipAllowed) {
        return {Decision::Retreat,
                ctx.mayClaimBall ? "yield_to_teammate_lead" : "outside_claim_zone"};
    }

    const double threshold = std::max(0.0, ctx.chaseThreshold);
    const double approachRange = threshold * (ctx.wasChasing ? 0.90 : 1.0);
    if (std::isfinite(ctx.ballRange) && ctx.ballRange > approachRange) {
        return {Decision::Chase,
                ctx.postBlockClearance ? "post_block_chase" : "claim_chase"};
    }

    return ctx.alignedForKick
        ? DecisionOutput{Decision::Kick, "aligned_clearance_kick"}
        : DecisionOutput{Decision::Adjust, "align_for_clearance"};
}

} // namespace goalkeeper

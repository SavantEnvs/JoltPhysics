// Fuzz target: ObjectStreamIn::sReadObject for the character-animation roots that the samples load
// from Assets/Human*.tof: RagdollSettings, Skeleton and SkeletalAnimation (text "TOS" or binary
// "BOS" object stream), followed by the post-load processing the samples do.
// The first input byte picks the root type; the rest is the object stream.
#include "fuzz_common.h"

#include <Jolt/ObjectStream/ObjectStreamIn.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <Jolt/Skeleton/Skeleton.h>
#include <Jolt/Skeleton/SkeletalAnimation.h>
#include <Jolt/Skeleton/SkeletonPose.h>

#include <sstream>
#include <string>

using namespace JPH;

extern "C" int LLVMFuzzerInitialize(int *, char ***) { fuzz::InitJolt(); return 0; }

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	if (size < 1)
		return -1;
	uint8_t kind = data[0] % 3;
	std::istringstream stream(std::string(reinterpret_cast<const char *>(data + 1), size - 1), std::ios::in | std::ios::binary);

	if (kind == 0)
	{
		Ref<RagdollSettings> ragdoll;
		if (!ObjectStreamIn::sReadObject(stream, ragdoll) || ragdoll == nullptr)
			return 0;
		Skeleton *skeleton = ragdoll->GetSkeleton();
		if (skeleton == nullptr)
			return 0;
		skeleton->CalculateParentJointIndices();
		(void)skeleton->AreJointsCorrectlyOrdered();
		// Ragdoll.h: mParts is "1-on-1 with mSkeleton.GetJoints()"; the rest of the API relies on it.
		if ((int)ragdoll->mParts.size() != skeleton->GetJointCount())
			return 0;
		ragdoll->CalculateBodyIndexToConstraintIndex();
		ragdoll->CalculateConstraintIndexToBodyIdxPair();
		ragdoll->Stabilize();
		ragdoll->DisableParentChildCollisions();
	}
	else if (kind == 1)
	{
		Ref<Skeleton> skeleton;
		if (!ObjectStreamIn::sReadObject(stream, skeleton) || skeleton == nullptr)
			return 0;
		skeleton->CalculateParentJointIndices();
		(void)skeleton->AreJointsCorrectlyOrdered();
	}
	else
	{
		Ref<SkeletalAnimation> anim;
		if (!ObjectStreamIn::sReadObject(stream, anim) || anim == nullptr)
			return 0;
		(void)anim->GetDuration();

		// Sample() writes into a pose whose skeleton must contain every animated joint by name
		// (SkeletalAnimation.cpp looks each one up), so give it exactly that skeleton.
		Ref<Skeleton> skeleton = new Skeleton;
		for (const SkeletalAnimation::AnimatedJoint &aj : anim->GetAnimatedJoints())
		{
			if (aj.mKeyframes.empty())
				return 0; // nothing to sample for this joint
			if (skeleton->GetJointIndex(aj.mJointName) < 0)
				skeleton->AddJoint(aj.mJointName);
		}
		SkeletonPose pose;
		pose.SetSkeleton(skeleton);
		float d = anim->GetDuration();
		for (float t : { 0.0f, 0.5f * d, d, 2.0f * d + 0.1f })
			if (t >= 0.0f && t == t)
				anim->Sample(t, pose);
		pose.CalculateJointMatrices();
	}
	return 0;
}

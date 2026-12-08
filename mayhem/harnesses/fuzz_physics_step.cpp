// Fuzz target: a full PhysicsSystem simulation with fuzz-chosen (small) limits, fuzz-built bodies and
// constraints, stepped with PhysicsSystem::Update: broad phase, narrow phase, contact constraint
// manager and its lock-free contact cache (which overflows with small limits), island builder,
// constraint solver, CCD (LinearCast motion quality).
#include "fuzz_common.h"

#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>

using namespace JPH;

namespace {

constexpr ObjectLayer cNonMoving = 0;
constexpr ObjectLayer cMoving = 1;

class ObjectLayerPairFilterImpl final : public ObjectLayerPairFilter
{
public:
	bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override { return a == cMoving || b == cMoving; }
};

class BPLayerInterfaceImpl final : public BroadPhaseLayerInterface
{
public:
	uint GetNumBroadPhaseLayers() const override { return 2; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer l) const override { return BroadPhaseLayer(BroadPhaseLayer::Type(l)); }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName(BroadPhaseLayer l) const override { return (BroadPhaseLayer::Type)l == 0 ? "NON_MOVING" : "MOVING"; }
#endif
};

class ObjectVsBroadPhaseLayerFilterImpl final : public ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override { return a == cMoving || (BroadPhaseLayer::Type)b == cMoving; }
};

#ifdef JPH_ENABLE_ASSERTS
// The small limits are chosen on purpose so the contact / body-pair caches overflow. Update() reports that
// to the caller as an EPhysicsUpdateError ("Some contacts were ignored. Increase inMaxContactConstraints",
// EPhysicsUpdateError.h) and, in assert builds, also asserts on it just before returning. Let exactly that
// assert continue (return false = no breakpoint); every other assert aborts.
bool AssertFailedAllowUpdateErrors(const char *inExpression, const char *inMessage, const char *inFile, uint inLine)
{
	if (strcmp(inExpression, "errors == EPhysicsUpdateError::None") == 0)
		return false;
	return fuzz::AbortOnAssert(inExpression, inMessage, inFile, inLine);
}
#endif

} // namespace

extern "C" int LLVMFuzzerInitialize(int *, char ***)
{
	fuzz::InitJolt();
	JPH_IF_ENABLE_ASSERTS(AssertFailed = AssertFailedAllowUpdateErrors;)
	return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	fuzz::Reader r(data, size);

	// TempAllocatorMalloc, not the TempAllocatorImpl arena: every temp allocation in Update is its own
	// malloc, so ASan sees overflows between them (upstream's ASan setup: JPH_DISABLE_TEMP_ALLOCATOR,
	// Build/README.md, UnitTests/PhysicsTestContext.cpp).
	static TempAllocatorMalloc temp_allocator;
	static JobSystemSingleThreaded job_system(cMaxPhysicsJobs);
	static BPLayerInterfaceImpl bp_interface;
	static ObjectVsBroadPhaseLayerFilterImpl ovb_filter;
	static ObjectLayerPairFilterImpl ol_filter;

	uint max_bodies = 4 + r.U8() % 61;
	uint max_body_pairs = 1 + r.U8() % 64;
	uint max_contacts = 1 + r.U8() % 64;

	PhysicsSystem system;
	system.Init(max_bodies, 0, max_body_pairs, max_contacts, bp_interface, ovb_filter, ol_filter);

	PhysicsSettings ps;
	ps.mNumVelocitySteps = 1 + r.U8() % 10;
	ps.mNumPositionSteps = r.U8() % 4;
	ps.mUseBodyPairContactCache = (r.U8() & 1) != 0;
	ps.mUseManifoldReduction = (r.U8() & 1) != 0;
	ps.mAllowSleeping = (r.U8() & 1) != 0;
	system.SetPhysicsSettings(ps);
	system.SetGravity(r.V3(-20, 20));

	BodyInterface &bi = system.GetBodyInterfaceNoLock();

	// Static floor so there is always something to land on
	bi.CreateAndAddBody(BodyCreationSettings(new BoxShape(Vec3(50, 1, 50)), RVec3(0, -1, 0), Quat::sIdentity(), EMotionType::Static, cNonMoving), EActivation::DontActivate);

	Array<BodyID> ids;
	uint n = 1 + r.U8() % 48;
	for (uint i = 0; i < n && !r.Empty(); ++i)
	{
		RefConst<Shape> shape = fuzz::BuildShape(r);
		if (shape == nullptr)
			continue;
		uint8_t mt = r.U8() % 4;
		EMotionType motion = mt == 0 ? EMotionType::Static : (mt == 1 ? EMotionType::Kinematic : EMotionType::Dynamic);
		// Dynamic bodies need a shape with a mass (MeshShape/HeightFieldShape/TriangleShape have none
		// unless the mass is overridden, see BodyCreationSettings::mOverrideMassProperties)
		BodyCreationSettings bcs(shape, RVec3(r.V3(-4, 4)), r.Rot(), motion, motion == EMotionType::Static ? cNonMoving : cMoving);
		bcs.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		bcs.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3::sReplicate(1.0f), r.Float(1.0f, 100.0f));
		// LinearCast needs a shape with an inner radius (PhysicsSystem.cpp: JPH_ASSERT(inner_radius > 0.0f,
		// "... this makes the shape unsuitable for the linear cast motion quality ..."); e.g. triangles have none.
		bcs.mMotionQuality = ((r.U8() & 1) && shape->GetInnerRadius() > 0.0f) ? EMotionQuality::LinearCast : EMotionQuality::Discrete;
		bcs.mLinearVelocity = r.V3(-30, 30);
		bcs.mAngularVelocity = r.V3(-10, 10);
		bcs.mFriction = r.Float(0, 1);
		bcs.mRestitution = r.Float(0, 1);
		bcs.mEnhancedInternalEdgeRemoval = (r.U8() & 1) != 0;
		BodyID id = bi.CreateAndAddBody(bcs, EActivation::Activate);
		if (!id.IsInvalid())
			ids.push_back(id);
	}

	// Constraints between pairs of created bodies
	uint nc = ids.size() >= 2 ? r.U8() % 8 : 0;
	for (uint i = 0; i < nc; ++i)
	{
		BodyID a = ids[r.U8() % ids.size()], b = ids[r.U8() % ids.size()];
		if (a == b)
			continue;
		RVec3 p(r.V3(-4, 4));
		Ref<TwoBodyConstraintSettings> cs;
		switch (r.U8() % 8)
		{
		case 0: { auto *s = new PointConstraintSettings; s->mPoint1 = s->mPoint2 = p; cs = s; break; }
		case 1: { auto *s = new DistanceConstraintSettings; s->mPoint1 = p; s->mPoint2 = p + RVec3(r.V3(-1, 1)); cs = s; break; }
		case 2: { auto *s = new HingeConstraintSettings; s->mPoint1 = s->mPoint2 = p; s->mLimitsMin = -r.Float(0, 3.14f); s->mLimitsMax = r.Float(0, 3.14f); cs = s; break; }
		case 3: { auto *s = new FixedConstraintSettings; s->mAutoDetectPoint = true; cs = s; break; }
		case 4: { auto *s = new SliderConstraintSettings; s->mAutoDetectPoint = true; s->mLimitsMin = -r.Float(0, 2); s->mLimitsMax = r.Float(0, 2); cs = s; break; }
		case 5: { auto *s = new ConeConstraintSettings; s->mPoint1 = s->mPoint2 = p; s->mHalfConeAngle = r.Float(0, 3.14f); cs = s; break; }
		case 6: { auto *s = new SwingTwistConstraintSettings; s->mPosition1 = s->mPosition2 = p; s->mNormalHalfConeAngle = r.Float(0, 3.14f); s->mPlaneHalfConeAngle = r.Float(0, 3.14f); s->mTwistMinAngle = -r.Float(0, 3.14f); s->mTwistMaxAngle = r.Float(0, 3.14f); cs = s; break; }
		default: { auto *s = new SixDOFConstraintSettings; s->mPosition1 = s->mPosition2 = p; for (int ax = 0; ax < SixDOFConstraintSettings::EAxis::Num; ++ax) if (r.U8() & 1) s->MakeFixedAxis((SixDOFConstraintSettings::EAxis)ax); cs = s; break; }
		}
		Constraint *c = bi.CreateConstraint(cs, a, b);
		if (c != nullptr)
			system.AddConstraint(c);
	}

	system.OptimizeBroadPhase();

	uint steps = 1 + r.U8() % 16;
	for (uint s = 0; s < steps; ++s)
	{
		system.Update(1.0f / 60.0f, 1 + r.U8() % 2, &temp_allocator, &job_system);
		// Poke the scene in between steps
		if (!ids.empty() && (r.U8() & 1))
			bi.AddImpulse(ids[r.U8() % ids.size()], r.V3(-100, 100));
	}

	// Query the result
	RRayCast ray { RVec3(r.V3(-10, 10)), r.V3(-20, 20) };
	AllHitCollisionCollector<CastRayCollector> hits;
	system.GetNarrowPhaseQuery().CastRay(ray, RayCastSettings(), hits);

	// Bodies and constraints are released by ~PhysicsSystem
	return 0;
}

// Fuzz target: ShapeSettings::Create() for every shape type (ConvexHullBuilder, AABBTree/MeshShape
// builder, HeightField encoder, compounds, decorators) from fuzz-chosen geometry, then the shape
// query API on the result: CastRay, CollidePoint, GetSupportingFace, GetTriangles*, mass/volume.
#include "fuzz_common.h"

#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Geometry/Plane.h>

using namespace JPH;

extern "C" int LLVMFuzzerInitialize(int *, char ***) { fuzz::InitJolt(); return 0; }

extern "C" int LLVMFuzzerTestOneInput(const uint8_t *data, size_t size)
{
	fuzz::InitJolt();
	fuzz::Reader r(data, size);
	RefConst<Shape> shape = fuzz::BuildShape(r);
	if (shape == nullptr)
		return 0;

	Vec3 scale = fuzz::ValidScale(shape, r.Scale());

	// Bounds / mass / volume / stats
	AABox bounds = shape->GetLocalBounds();
	(void)bounds;
	(void)shape->GetVolume();
	if (shape->GetType() != EShapeType::HeightField && shape->GetSubType() != EShapeSubType::Mesh && shape->GetSubType() != EShapeSubType::Triangle)
		(void)shape->GetMassProperties();
	(void)shape->GetStats();

	const bool all_convex = fuzz::AllLeavesConvex(shape);
	int queries = 1 + r.U8() % 8;
	for (int q = 0; q < queries && !r.Empty(); ++q)
	{
		// Ray cast, all hits and closest hit
		RayCast ray { r.V3(-10, 10), r.V3(-20, 20) };
		RayCastResult hit;
		shape->CastRay(ray, SubShapeIDCreator(), hit);
		RayCastSettings rs;
		rs.mTreatConvexAsSolid = (r.U8() & 1) != 0;
		AllHitCollisionCollector<CastRayCollector> rays;
		shape->CastRay(ray, rs, SubShapeIDCreator(), rays);

		// Point query
		AllHitCollisionCollector<CollidePointCollector> pts;
		shape->CollidePoint(r.V3(-10, 10), SubShapeIDCreator(), pts);

		// Supporting face for a hit sub shape
		for (const RayCastResult &h : rays.mHits)
		{
			Shape::SupportingFace face;
			Vec3 dir = r.V3(-1, 1);
			if (dir.IsNearZero())
				dir = Vec3::sAxisY();
			shape->GetSupportingFace(h.mSubShapeID2, dir, scale, Mat44::sIdentity(), face);
			(void)shape->GetSurfaceNormal(h.mSubShapeID2, ray.GetPointOnRay(h.mFraction));
			break;
		}

		// Submerged volume (not supported on mesh / height field leaves, see fuzz::AllLeavesConvex)
		float total, submerged;
		Vec3 cob;
		Vec3 n = r.V3(-1, 1);
		if (!n.IsNearZero() && all_convex)
			shape->GetSubmergedVolume(Mat44::sRotationTranslation(r.Rot(), r.V3(-5, 5)), scale, Plane::sFromPointAndNormal(Vec3::sZero(), n.Normalized()), total, submerged, cob JPH_IF_DEBUG_RENDERER(, RVec3::sZero()));
	}

	// Triangle extraction. GetTrianglesStart is only valid on leaf shapes (CompoundShape.h / DecoratedShape:
	// "Cannot call on non-leaf shapes, use CollectTransformedShapes to collect the leaves first!"), so
	// collect the leaves first, as TransformedShape users do.
	AABox box(r.V3(-20, 0), r.V3(0, 20));
	AllHitCollisionCollector<TransformedShapeCollector> leaves;
	shape->CollectTransformedShapes(box, r.V3(-5, 5), r.Rot(), scale, SubShapeIDCreator(), leaves, { });
	Float3 verts[Shape::cGetTrianglesMinTrianglesRequested * 3];
	for (const TransformedShape &ts : leaves.mHits)
	{
		Shape::GetTrianglesContext ctx;
		ts.GetTrianglesStart(ctx, box, RVec3::sZero());
		for (int iter = 0; iter < 64; ++iter)
			if (ts.GetTrianglesNext(ctx, Shape::cGetTrianglesMinTrianglesRequested, verts) == 0)
				break;
	}
	return 0;
}

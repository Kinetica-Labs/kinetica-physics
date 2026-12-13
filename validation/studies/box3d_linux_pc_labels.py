"""Взаимоисключающие метки счётчика команд. Привязки исходных строк действуют на проверенных SHA."""
import re


# Одна метка на RIP. atom допускает лишь локально наблюдаемую операцию с однородной единицей;
# indexed — адрес принадлежит целой процедуре с доказанным входным счётчиком. Это разные доли.
ATOMS = {
    "warm.normal_row":"lane_row_step", "warm.patch_impulse":"lane_patch_step", "push.normal_row":"lane_row_step",
    "push.normal_setup":"lane_patch_step", "relax.normal_row":"lane_row_step", "relax.normal_setup":"lane_patch_step",
    "relax.load_lever":"lane_row_step", "relax.twist":"lane_patch_step", "relax.tangent":"lane_patch_step",
    "motion.velocity":"body_step", "motion.position":"body_step",
    "search.gjk_narrow":"gjk_narrow", "search.faces":"sat_faces", "search.edges":"sat_edges",
    "search.sat_combined":"sat_combined", "search.clip":"face_clip", "search.plane":"plane_test",
    "search.sphere_test":"sphere_test", "prepare.body_properties":"body_frame",
    "geometry.rotate_hull":"transformed_hull", "geometry.local_hull":"transformed_hull",
}
for phase_name in ("warm","push","relax"):
    for action in ("gather","scatter"):
        ATOMS[phase_name+"."+action] = "packet_body_access"
INDEXED = {
    "warm.kernel":"patch_step","push.kernel":"patch_step","relax.kernel":"patch_step",
    "store.impulses":"patch", "search.fresh_call":"fresh", "search.hull_manifold":"hull_manifold",
}
PHASE_NAMES = ("warm.kernel","push.kernel","relax.kernel","store.restitution")


def old_kernel(stack, phase):
    normal = "relax" if phase else "push"
    for file,line,_ in stack:
        if file == "ContactKernel.h":
            for lo,hi,operation in ((17,19,"warm.normal_row"),(21,25,"warm.patch_impulse"),(42,44,normal+".normal_setup"),
                    (46,59,normal+".normal_row"),(61,61,"relax.load_lever"),(67,73,"relax.rolling"),
                    (76,80,"relax.twist"),(83,91,"relax.tangent"),(108,125,"store.restitution")):
                if lo<=line<=hi:
                    return operation
    return None


# Локальный номер строки внутри цикла по точкам/площадкам. Остальные строки функции остаются услугами всего прохода.
NATIVE_ROWS = {
    "contact_solver_wide.inl": ((1047,1053,"warm.normal_row"),(1056,1066,"warm.patch_impulse"),
                    (1135,1140,"push.normal_setup"),(1142,1181,"push.normal_row"),
                    (1223,1225,"relax.normal_setup"),(1228,1228,"relax.normal_setup"),(1229,1230,"relax.tangent"),
                    (1237,1262,"relax.normal_row"),(1263,1264,"relax.load_lever"),(1266,1269,"relax.normal_row"),
                    (1274,1303,"relax.rolling"),(1308,1316,"relax.twist"),(1321,1368,"relax.tangent")),
    "contact_solver.c": ((331,338,"warm.normal_row"),(342,353,"warm.patch_impulse"),(432,482,"push.normal_row"),
                    (554,582,"relax.normal_row"),(583,584,"relax.load_lever"),(587,592,"relax.normal_row"),
                    (597,605,"relax.twist"),(609,625,"relax.rolling"),(630,672,"relax.tangent")),
}


def native_kernel(stack):
    for file,line,_ in stack:
        for lo,hi,name in NATIVE_ROWS.get(file,()):
            if lo <= line <= hi:
                return name
    return None


K_FUNCTIONS = (
    (r"kp::boxstep::integrateVelocity\(","motion.velocity"),(r"kp::boxstep::integratePosition\(","motion.position"),
    (r"kp::boxstep::publish\(","store.body"),(r"kp::boxstep::store\(","store.impulses"),
    (r"kp::boxstep::properties\(","prepare.body_properties"),
    (r"kp::boxstep::(?:prepareScalar|prepareAllScalar|prepare|prepareMasses|takePoints|makeWide|prepareRolling|recoverFriction)[(<]","prepare.contacts"),
    (r"kp::boxstep::(?:Packet::prepare|Pack(?:ed|et)Solver::Pack(?:ed|et)Solver)\(","prepare.pack"),
    (r"kp::boxstep::Packet::store\(","store.impulses"),
    (r"kp::boxstep::(?:updateSchedule|color|orderByColor|PacketOrder::insert)\(","prepare.color"),
    (r"kp::boxstep::(?:RecycledContacts::(?:recover|sameShapes)|RelativePose::fits)\(|kp::(?:RelativePose::fits|EmptyPairMemory::recover)\(","search.recycle_probe"),
    (r"kp::boxstep::RecycledContacts::remember","prepare.cache_write"),(r"kp::EmptyPairMemory::","search.cache"),
    (r"kp::RecycledContactGaps::","cache.unplaced"),(r"kp::ShapePairSearch::finishMotion\(","ccd.motion_screen"),
    (r"kp::ShapePairSearch::sweepFraction\(|kp::firstHit\(","ccd.sweep"),
    (r"kp::ShapePairSearch::updateCandidates\(","search.broad"),(r"kp::ShapePairSearch::(?:updateShapes|Extent::update)\(","search.proxy"),
    (r"kp::CandidateMemory::","search.broad"),(r"kp::spheresApart\(","search.sphere_test"),
    (r"kp::TransformedHull::TransformedHull\(kp::ConvexHull const&, kp::Transform const&\)","geometry.rotate_hull"),
    (r"kp::TransformedHull::TransformedHull\(kp::ConvexHull const&\)","geometry.local_hull"),
    (r"kp::ConvexHull::support\(","geometry.hull_support"),
    (r"kp::ShapePairSearch::collect\(","search.candidate_dispatch"),
    (r"kp::(?:examineIncidentPair\(|examineWithin<false>)","search.fresh_call"),
    (r"kp::(?:referenceFace|findEdgeAbove)\(","search.sat_face_or_edge"),
    (r"kp::sat::faceAxis\(","search.faces"),(r"kp::sat::bestEdgePair\(","search.edges"),
    (r"kp::(?:findFaceAxis|findContactAxis|findSeparatingAxis|sat::)","search.sat_unplaced"),
    (r"kp::clip::clipAgainstFace<false>","search.clip"),
    (r"kp::(?:clip::|HullVsHullAlgorithm::clipFaces)","search.clip_unplaced"),
    (r"kp::HullVsHullAlgorithm::incidentPatch\(|kp::finitePatch\(","search.hull_manifold"),
    (r"kp::HullVsHullAlgorithm::","search.hull_unplaced"),
    (r"kp::(?:closestPoints(?:Of)?\(|gjk::)","search.gjk_unplaced"),(r"kp::DynamicTree::","tree.unplaced"),
    (r"kp::SeparationMemory::(?:holding|entryOf|replace)","search.separation"),
)
BOX_FUNCTIONS = (
    (r"\bb3IntegrateVelocitiesTask\b","motion.velocity"),(r"\bb3IntegratePositionsTask\b","motion.position"),
    (r"\bb3(?:SolveContinuous|ContinuousQueryCallback|TimeOfImpact|BulletBodyTask)\b","ccd.sweep"),
    (r"\bb3IsShapeFast\b","ccd.motion_screen"),
    (r"\bb3(?:AddContactToGraph|RemoveContactFromGraph)\b","prepare.color"),
    (r"\bb3Prepare(?:ConstraintW|Contacts)","prepare.contacts"),(r"\bb3WarmStartContacts","warm.kernel"),
    (r"\bb3PushContacts","push.kernel"),(r"\bb3SolveContacts","relax.kernel"),
    (r"\bb3StoreImpulses","store.impulses"),(r"\bb3ApplyRestitution","store.restitution"),
    (r"\bb3(?:BuildFace[AB]Contact|ClipPolygon|FindIncidentFace|BuildPolygon)\b","search.clip"),
    (r"\bb3ComputeSeparatingAxis(?:AtWidth|W[48])\b","search.sat_combined"),
    (r"\bb3FindHullSupportVertex\b","search.sat_cache_support"),
    (r"\bb3(?:ComputeHullAABB|ComputeFatShapeAABB)\b","geometry.bounds"),
    (r"\bb3CollideHullsAtWidth\b","search.hull_manifold"),(r"\bb3Update(?:Convex)?Contact\b","search.fresh_call"),
    (r"\bb3(?:Find|Query)(?:Face|Edge)","search.sat_unplaced"),(r"\bb3(?:BuildFaceBContact|ClipSegment|BuildPolygon)","search.clip_unplaced"),
    (r"\bb3(?:ShapeDistance|SolveSimplex|GetProxySupport|ComputeWitnessPoints)","search.gjk_unplaced"),
    (r"\bb3(?:BroadPhase_|UpdateBroadPhase|CrossPairsTask|SelfPairsTask|CollideCrossPairs|CollideProxyAndSubtree|FlushCandidatePairs)","search.broad"),
    (r"\bb3DynamicTree_","tree.unplaced"),(r"\bb3CollideTask\b","search.candidate_dispatch"),
    (r"\bb3FinalizeBodiesTask\b","store.body"),
)


def inside(stack, pattern):
    return any(re.search(pattern,name) for _,_,name in stack)


def kin_symbol(name):
    if re.search(r"kp::boxstep::(?:warm|bounce)<",name):
        return "warm.kernel" if "::warm<" in name else "store.restitution"
    if re.search(r"kp::boxstep::(?:normals|solve)<(?:true|false),",name):
        return "push.kernel" if "<true," in name else "relax.kernel"
    phase = re.search(r"(?:pass|kernel|solve|scalarKernel)<\(kp::boxstep::Pass\)([0-3])",name)
    return PHASE_NAMES[int(phase[1])] if phase else None


def vector_access(stack,engine):
    """Две стороны полного W8-пакета. Пропуск записи статического тела остаётся частью цены вызова."""
    for file,line,name in stack:
        if file=="Wide.cpp" and (29<=line<=43 or 45<=line<=54):
            action = "gather" if line<=43 else "scatter"
            break
        if engine=="box" and ("b3GatherBodies" in name or "b3ScatterBodies" in name):
            action = "gather" if "Gather" in name else "scatter"
            break
    else:
        return None
    for _,_,name in stack:
        if engine=="ours":
            phase=kin_symbol(name)
            if phase in PHASE_NAMES[:3]: return phase.split(".")[0]+"."+action
        if engine=="box":
            for prefix,phase in (("b3WarmStartContacts","warm"),("b3PushContacts","push"),("b3SolveContacts","relax")):
                if prefix in name: return phase+"."+action
    return None


def classify(stack, engine, phase):
    leaf = old_kernel(stack,phase) if engine=="ours" else native_kernel(stack)
    if leaf:
        return leaf
    access = vector_access(stack,engine)
    if access:
        return access
    chain = [(f,l,n.replace("(anonymous namespace)::","")) for f,l,n in stack]
    if engine=="box" and chain and chain[0][2].startswith("native_stage."):
        case=chain[0][2].split(".")[-1]
        return "motion."+case if case in ("velocity","position") else "driver."+case
    if engine=="ours":
        if inside(chain,r"kp::referenceFace\("): return "search.faces"
        if inside(chain,r"kp::findEdgeAbove\("): return "search.edges"
        if inside(chain,r"kp::clip::contactPoints<false") and inside(chain,r"kp::finitePatch\("): return "search.clip"
        if inside(chain,r"kp::againstPlane<false"): return "search.plane"
    gjk = r"kp::(?:closestPoints(?:Of)?\(|gjk::)" if engine=="ours" else r"\bb3(?:ShapeDistance|SolveSimplex)"
    caller = r"kp::(?:examineIncidentPair\(|examineWithin<false>)" if engine=="ours" else r"\bb3CollideHullAnd(?:Capsule|Sphere)"
    if inside(chain,gjk) and inside(chain,caller): return "search.gjk_narrow"
    for _,_,name in chain:
        if engine=="ours":
            via = kin_symbol(name)
            if via: return via
        for rule,op in K_FUNCTIONS if engine=="ours" else BOX_FUNCTIONS:
            if re.search(rule,name): return op
    return "residual.exe"

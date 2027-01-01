/*
 * Copyright 2026 Actua Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal ABI-safe C accessor bridge for MuJoCo 4.2.x structs.
 * Compiled directly against <mujoco/mujoco.h> so Rust code never relies on
 * fragile hand-computed struct offsets across MuJoCo 4.2.x patch releases.
 */

#include <mujoco/mujoco.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ---- Compile-time ABI guards against <mujoco/mjtype.h> (MuJoCo 4.2.0+) ---- */
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(mjWARN_INERTIA == 0, "mjWARN_INERTIA ABI mismatch");
_Static_assert(mjWARN_CONTACTFULL == 1, "mjWARN_CONTACTFULL ABI mismatch");
_Static_assert(mjWARN_CNSTRFULL == 2, "mjWARN_CNSTRFULL ABI mismatch");
_Static_assert(mjWARN_BADQPOS == 3, "mjWARN_BADQPOS ABI mismatch");
_Static_assert(mjWARN_BADQVEL == 4, "mjWARN_BADQVEL ABI mismatch");
_Static_assert(mjWARN_BADQACC == 5, "mjWARN_BADQACC ABI mismatch");
_Static_assert(mjWARN_BADCTRL == 6, "mjWARN_BADCTRL ABI mismatch");
_Static_assert(mjNWARNING == 7, "mjNWARNING ABI mismatch");
_Static_assert(mjOBJ_BODY == 1, "mjOBJ_BODY ABI mismatch");
_Static_assert(mjOBJ_JOINT == 3, "mjOBJ_JOINT ABI mismatch");
_Static_assert(mjOBJ_GEOM == 5, "mjOBJ_GEOM ABI mismatch");
_Static_assert(mjOBJ_SITE == 6, "mjOBJ_SITE ABI mismatch");
_Static_assert(mjOBJ_CAMERA == 7, "mjOBJ_CAMERA ABI mismatch");
_Static_assert(mjOBJ_MESH == 10, "mjOBJ_MESH ABI mismatch");
_Static_assert(mjOBJ_EQUALITY == 17, "mjOBJ_EQUALITY ABI mismatch");
_Static_assert(mjOBJ_TENDON == 18, "mjOBJ_TENDON ABI mismatch");
_Static_assert(mjOBJ_ACTUATOR == 19, "mjOBJ_ACTUATOR ABI mismatch");
_Static_assert(mjOBJ_SENSOR == 20, "mjOBJ_SENSOR ABI mismatch");
_Static_assert(mjOBJ_KEY == 24, "mjOBJ_KEY ABI mismatch");
_Static_assert(mjGEOM_PLANE == 0, "mjGEOM_PLANE ABI mismatch");
_Static_assert(mjGEOM_SPHERE == 2, "mjGEOM_SPHERE ABI mismatch");
_Static_assert(mjGEOM_CAPSULE == 3, "mjGEOM_CAPSULE ABI mismatch");
_Static_assert(mjGEOM_ELLIPSOID == 4, "mjGEOM_ELLIPSOID ABI mismatch");
_Static_assert(mjGEOM_CYLINDER == 5, "mjGEOM_CYLINDER ABI mismatch");
_Static_assert(mjGEOM_BOX == 6, "mjGEOM_BOX ABI mismatch");
_Static_assert(mjGEOM_MESH == 7, "mjGEOM_MESH ABI mismatch");
_Static_assert(mjJNT_FREE == 0, "mjJNT_FREE ABI mismatch");
_Static_assert(mjJNT_BALL == 1, "mjJNT_BALL ABI mismatch");
_Static_assert(mjJNT_SLIDE == 2, "mjJNT_SLIDE ABI mismatch");
_Static_assert(mjJNT_HINGE == 3, "mjJNT_HINGE ABI mismatch");
_Static_assert(mjLIMITED_FALSE == 0, "mjLIMITED_FALSE ABI mismatch");
_Static_assert(mjLIMITED_TRUE == 1, "mjLIMITED_TRUE ABI mismatch");
_Static_assert(mjTRN_JOINT == 0, "mjTRN_JOINT ABI mismatch");
_Static_assert(mjTRN_JOINTINPARENT == 1, "mjTRN_JOINTINPARENT ABI mismatch");
_Static_assert(mjTRN_TENDON == 3, "mjTRN_TENDON ABI mismatch");
_Static_assert(mjEQ_JOINT == 2, "mjEQ_JOINT ABI mismatch");
_Static_assert(mjWRAP_JOINT == 1, "mjWRAP_JOINT ABI mismatch");
#else
typedef char actua_assert_warn_inertia[(mjWARN_INERTIA == 0) ? 1 : -1];
typedef char actua_assert_warn_contactfull[(mjWARN_CONTACTFULL == 1) ? 1 : -1];
typedef char actua_assert_warn_cnstrfull[(mjWARN_CNSTRFULL == 2) ? 1 : -1];
typedef char actua_assert_warn_badqpos[(mjWARN_BADQPOS == 3) ? 1 : -1];
typedef char actua_assert_warn_badqvel[(mjWARN_BADQVEL == 4) ? 1 : -1];
typedef char actua_assert_warn_badqacc[(mjWARN_BADQACC == 5) ? 1 : -1];
typedef char actua_assert_warn_badctrl[(mjWARN_BADCTRL == 6) ? 1 : -1];
typedef char actua_assert_nwarning[(mjNWARNING == 7) ? 1 : -1];
typedef char actua_assert_obj_body[(mjOBJ_BODY == 1) ? 1 : -1];
typedef char actua_assert_obj_joint[(mjOBJ_JOINT == 3) ? 1 : -1];
typedef char actua_assert_obj_geom[(mjOBJ_GEOM == 5) ? 1 : -1];
typedef char actua_assert_obj_site[(mjOBJ_SITE == 6) ? 1 : -1];
typedef char actua_assert_obj_camera[(mjOBJ_CAMERA == 7) ? 1 : -1];
typedef char actua_assert_obj_mesh[(mjOBJ_MESH == 10) ? 1 : -1];
typedef char actua_assert_obj_equality[(mjOBJ_EQUALITY == 17) ? 1 : -1];
typedef char actua_assert_obj_tendon[(mjOBJ_TENDON == 18) ? 1 : -1];
typedef char actua_assert_obj_actuator[(mjOBJ_ACTUATOR == 19) ? 1 : -1];
typedef char actua_assert_obj_sensor[(mjOBJ_SENSOR == 20) ? 1 : -1];
typedef char actua_assert_obj_key[(mjOBJ_KEY == 24) ? 1 : -1];
typedef char actua_assert_geom_plane[(mjGEOM_PLANE == 0) ? 1 : -1];
typedef char actua_assert_geom_sphere[(mjGEOM_SPHERE == 2) ? 1 : -1];
typedef char actua_assert_geom_capsule[(mjGEOM_CAPSULE == 3) ? 1 : -1];
typedef char actua_assert_geom_ellipsoid[(mjGEOM_ELLIPSOID == 4) ? 1 : -1];
typedef char actua_assert_geom_cylinder[(mjGEOM_CYLINDER == 5) ? 1 : -1];
typedef char actua_assert_geom_box[(mjGEOM_BOX == 6) ? 1 : -1];
typedef char actua_assert_geom_mesh[(mjGEOM_MESH == 7) ? 1 : -1];
typedef char actua_assert_jnt_free[(mjJNT_FREE == 0) ? 1 : -1];
typedef char actua_assert_jnt_ball[(mjJNT_BALL == 1) ? 1 : -1];
typedef char actua_assert_jnt_slide[(mjJNT_SLIDE == 2) ? 1 : -1];
typedef char actua_assert_jnt_hinge[(mjJNT_HINGE == 3) ? 1 : -1];
typedef char actua_assert_limited_false[(mjLIMITED_FALSE == 0) ? 1 : -1];
typedef char actua_assert_limited_true[(mjLIMITED_TRUE == 1) ? 1 : -1];
typedef char actua_assert_trn_joint[(mjTRN_JOINT == 0) ? 1 : -1];
typedef char actua_assert_trn_jointinparent[(mjTRN_JOINTINPARENT == 1) ? 1 : -1];
typedef char actua_assert_trn_tendon[(mjTRN_TENDON == 3) ? 1 : -1];
typedef char actua_assert_eq_joint[(mjEQ_JOINT == 2) ? 1 : -1];
typedef char actua_assert_wrap_joint[(mjWRAP_JOINT == 1) ? 1 : -1];
#endif

int actua_mj_warn_inertia_idx(void) { return (int)mjWARN_INERTIA; }
int actua_mj_warn_contactfull_idx(void) { return (int)mjWARN_CONTACTFULL; }
int actua_mj_warn_cnstrfull_idx(void) { return (int)mjWARN_CNSTRFULL; }
int actua_mj_warn_badqpos_idx(void) { return (int)mjWARN_BADQPOS; }
int actua_mj_warn_badqvel_idx(void) { return (int)mjWARN_BADQVEL; }
int actua_mj_warn_badqacc_idx(void) { return (int)mjWARN_BADQACC; }
int actua_mj_warn_badctrl_idx(void) { return (int)mjWARN_BADCTRL; }
int actua_mj_nwarning_count(void) { return (int)mjNWARNING; }

/* ---- Cross-platform user callback accessors (MSVC DLL-import safe) ---- */

typedef void (*ActuaMjUserCallback)(const char*);

ActuaMjUserCallback actua_mj_get_user_warning(void) {
    return mju_user_warning;
}

void actua_mj_set_user_warning(ActuaMjUserCallback cb) {
    mju_user_warning = cb;
}

ActuaMjUserCallback actua_mj_get_user_error(void) {
    return mju_user_error;
}

void actua_mj_set_user_error(ActuaMjUserCallback cb) {
    mju_user_error = cb;
}

/* ---- VFS heap lifecycle (avoids exposing mjVFS size to Rust) ---- */

mjVFS* actua_mj_vfs_create(void) {
    mjVFS* vfs = (mjVFS*)malloc(sizeof(mjVFS));
    if (vfs != NULL) {
        mj_defaultVFS(vfs);
    }
    return vfs;
}

void actua_mj_vfs_destroy(mjVFS* vfs) {
    if (vfs != NULL) {
        mj_deleteVFS(vfs);
        free(vfs);
    }
}

/* ---- mjModel dimension & option accessors ---- */

int actua_mj_model_nq(const mjModel* m) { return (int)m->nq; }
int actua_mj_model_nv(const mjModel* m) { return (int)m->nv; }
int actua_mj_model_nu(const mjModel* m) { return (int)m->nu; }
int actua_mj_model_na(const mjModel* m) { return (int)m->na; }
int actua_mj_model_nbody(const mjModel* m) { return (int)m->nbody; }
int actua_mj_model_njnt(const mjModel* m) { return (int)m->njnt; }
int actua_mj_model_ngeom(const mjModel* m) { return (int)m->ngeom; }
int actua_mj_model_nsite(const mjModel* m) { return (int)m->nsite; }
int actua_mj_model_ncam(const mjModel* m) { return (int)m->ncam; }
int actua_mj_model_neq(const mjModel* m) { return (int)m->neq; }
int actua_mj_model_nmesh(const mjModel* m) { return (int)m->nmesh; }
int actua_mj_model_nmeshvert(const mjModel* m) { return (int)m->nmeshvert; }
int actua_mj_model_nmeshnormal(const mjModel* m) { return (int)m->nmeshnormal; }
int actua_mj_model_nmeshface(const mjModel* m) { return (int)m->nmeshface; }
int actua_mj_model_nmat(const mjModel* m) { return (int)m->nmat; }
int actua_mj_model_ntendon(const mjModel* m) { return (int)m->ntendon; }
int actua_mj_model_nkey(const mjModel* m) { return (int)m->nkey; }
int actua_mj_model_nsensor(const mjModel* m) { return (int)m->nsensor; }
int actua_mj_model_nsensordata(const mjModel* m) { return (int)m->nsensordata; }

double actua_mj_model_timestep(const mjModel* m) { return (double)m->opt.timestep; }
void actua_mj_model_set_timestep(mjModel* m, double dt) { m->opt.timestep = (mjtNum)dt; }
void actua_mj_model_gravity(const mjModel* m, double out[3]) {
    out[0] = (double)m->opt.gravity[0];
    out[1] = (double)m->opt.gravity[1];
    out[2] = (double)m->opt.gravity[2];
}
void actua_mj_model_set_gravity(mjModel* m, double gx, double gy, double gz) {
    m->opt.gravity[0] = (mjtNum)gx;
    m->opt.gravity[1] = (mjtNum)gy;
    m->opt.gravity[2] = (mjtNum)gz;
}
int actua_mj_model_integrator(const mjModel* m) { return m->opt.integrator; }
int actua_mj_model_iterations(const mjModel* m) { return m->opt.iterations; }

/* ---- mjModel array pointers ---- */

double* actua_mj_model_body_mass(mjModel* m) { return m->body_mass; }
double* actua_mj_model_body_inertia(mjModel* m) { return m->body_inertia; }
const int* actua_mj_model_body_parentid(const mjModel* m) { return m->body_parentid; }
const int* actua_mj_model_body_dofnum(const mjModel* m) { return m->body_dofnum; }
const int* actua_mj_model_body_weldid(const mjModel* m) { return m->body_weldid; }
const int* actua_mj_model_body_jntnum(const mjModel* m) { return m->body_jntnum; }
const int* actua_mj_model_body_jntadr(const mjModel* m) { return m->body_jntadr; }
const double* actua_mj_model_qpos0(const mjModel* m) { return m->qpos0; }
const int* actua_mj_model_jnt_type(const mjModel* m) { return m->jnt_type; }
const int* actua_mj_model_jnt_bodyid(const mjModel* m) { return m->jnt_bodyid; }
const int* actua_mj_model_jnt_qposadr(const mjModel* m) { return m->jnt_qposadr; }
const int* actua_mj_model_jnt_dofadr(const mjModel* m) { return m->jnt_dofadr; }
const double* actua_mj_model_jnt_axis(const mjModel* m) { return m->jnt_axis; }
int actua_mj_model_jnt_limited_at(const mjModel* m, int idx) {
    if (m == NULL || idx < 0 || idx >= m->njnt) return 0;
    return m->jnt_limited[idx] ? 1 : 0;
}
const double* actua_mj_model_jnt_range(const mjModel* m) { return m->jnt_range; }
const int* actua_mj_model_geom_type(const mjModel* m) { return m->geom_type; }
const int* actua_mj_model_geom_bodyid(const mjModel* m) { return m->geom_bodyid; }
const int* actua_mj_model_geom_dataid(const mjModel* m) { return m->geom_dataid; }
const int* actua_mj_model_geom_group(const mjModel* m) { return m->geom_group; }
const int* actua_mj_model_geom_contype(const mjModel* m) { return m->geom_contype; }
const int* actua_mj_model_geom_conaffinity(const mjModel* m) { return m->geom_conaffinity; }
const int* actua_mj_model_geom_matid(const mjModel* m) { return m->geom_matid; }
double* actua_mj_model_geom_size(mjModel* m) { return m->geom_size; }
double* actua_mj_model_geom_friction(mjModel* m) { return m->geom_friction; }
const float* actua_mj_model_geom_rgba(const mjModel* m) { return m->geom_rgba; }
const double* actua_mj_model_geom_pos(const mjModel* m) { return m->geom_pos; }
const double* actua_mj_model_geom_quat(const mjModel* m) { return m->geom_quat; }
const float* actua_mj_model_mat_rgba(const mjModel* m) { return m->mat_rgba; }
const float* actua_mj_model_mat_metallic(const mjModel* m) { return m->mat_metallic; }
const float* actua_mj_model_mat_roughness(const mjModel* m) { return m->mat_roughness; }
const float* actua_mj_model_mat_specular(const mjModel* m) { return m->mat_specular; }
const float* actua_mj_model_mat_shininess(const mjModel* m) { return m->mat_shininess; }
const int* actua_mj_model_site_bodyid(const mjModel* m) { return m->site_bodyid; }
const double* actua_mj_model_site_pos(const mjModel* m) { return m->site_pos; }
const double* actua_mj_model_site_quat(const mjModel* m) { return m->site_quat; }
const int* actua_mj_model_cam_bodyid(const mjModel* m) { return m->cam_bodyid; }
const double* actua_mj_model_cam_fovy(const mjModel* m) { return m->cam_fovy; }
const double* actua_mj_model_cam_pos(const mjModel* m) { return m->cam_pos; }
const double* actua_mj_model_cam_quat(const mjModel* m) { return m->cam_quat; }
const int* actua_mj_model_mesh_vertadr(const mjModel* m) { return m->mesh_vertadr; }
const int* actua_mj_model_mesh_vertnum(const mjModel* m) { return m->mesh_vertnum; }
const int* actua_mj_model_mesh_normaladr(const mjModel* m) { return m->mesh_normaladr; }
const int* actua_mj_model_mesh_normalnum(const mjModel* m) { return m->mesh_normalnum; }
const int* actua_mj_model_mesh_faceadr(const mjModel* m) { return m->mesh_faceadr; }
const int* actua_mj_model_mesh_facenum(const mjModel* m) { return m->mesh_facenum; }
const float* actua_mj_model_mesh_vert(const mjModel* m) { return m->mesh_vert; }
const float* actua_mj_model_mesh_normal(const mjModel* m) { return m->mesh_normal; }
const int* actua_mj_model_mesh_face(const mjModel* m) { return m->mesh_face; }
const int* actua_mj_model_mesh_facenormal(const mjModel* m) { return m->mesh_facenormal; }
const double* actua_mj_model_key_qpos(const mjModel* m) { return m->key_qpos; }
const double* actua_mj_model_key_ctrl(const mjModel* m) { return m->key_ctrl; }
const int* actua_mj_model_tendon_adr(const mjModel* m) { return m->tendon_adr; }
const int* actua_mj_model_tendon_num(const mjModel* m) { return m->tendon_num; }
const int* actua_mj_model_wrap_type(const mjModel* m) { return m->wrap_type; }
const int* actua_mj_model_wrap_objid(const mjModel* m) { return m->wrap_objid; }
const int* actua_mj_model_actuator_trntype(const mjModel* m) { return m->actuator_trntype; }
const int* actua_mj_model_actuator_trnid(const mjModel* m) { return m->actuator_trnid; }
int actua_mj_model_actuator_forcelimited_at(const mjModel* m, int idx) {
    if (m == NULL || idx < 0 || idx >= m->nu) return 0;
    return m->actuator_forcelimited[idx] ? 1 : 0;
}
const double* actua_mj_model_actuator_forcerange(const mjModel* m) { return m->actuator_forcerange; }
int actua_mj_model_actuator_ctrllimited_at(const mjModel* m, int idx) {
    if (m == NULL || idx < 0 || idx >= m->nu) return 0;
    return m->actuator_ctrllimited[idx] ? 1 : 0;
}
const double* actua_mj_model_actuator_ctrlrange(const mjModel* m) { return m->actuator_ctrlrange; }

/* ---- mjData scalar & array pointers ---- */

double actua_mj_data_time(const mjData* d) { return (double)d->time; }
int actua_mj_data_ncon(const mjData* d) { return (int)d->ncon; }
double actua_mj_data_energy_potential(const mjData* d) { return (double)d->energy[0]; }
double actua_mj_data_energy_kinetic(const mjData* d) { return (double)d->energy[1]; }

double* actua_mj_data_qpos(mjData* d) { return d->qpos; }
double* actua_mj_data_qvel(mjData* d) { return d->qvel; }
double* actua_mj_data_qacc(mjData* d) { return d->qacc; }
double* actua_mj_data_ctrl(mjData* d) { return d->ctrl; }
double* actua_mj_data_qfrc_applied(mjData* d) { return d->qfrc_applied; }
double* actua_mj_data_xfrc_applied(mjData* d) { return d->xfrc_applied; }
int actua_mj_data_set_eq_active(mjData* d, const mjModel* m, int idx, int active) {
    if (d == NULL || m == NULL || idx < 0 || idx >= m->neq) return 0;
    d->eq_active[idx] = active ? 1 : 0;
    return 1;
}
const double* actua_mj_data_xpos(const mjData* d) { return d->xpos; }
const double* actua_mj_data_xquat(const mjData* d) { return d->xquat; }
const double* actua_mj_data_xmat(const mjData* d) { return d->xmat; }
const double* actua_mj_data_xipos(const mjData* d) { return d->xipos; }
const double* actua_mj_data_cvel(const mjData* d) { return d->cvel; }
const double* actua_mj_data_geom_xpos(const mjData* d) { return d->geom_xpos; }
const double* actua_mj_data_geom_xmat(const mjData* d) { return d->geom_xmat; }
const double* actua_mj_data_site_xpos(const mjData* d) { return d->site_xpos; }
const double* actua_mj_data_site_xmat(const mjData* d) { return d->site_xmat; }
const double* actua_mj_data_cam_xpos(const mjData* d) { return d->cam_xpos; }
const double* actua_mj_data_cam_xmat(const mjData* d) { return d->cam_xmat; }
const double* actua_mj_data_qfrc_actuator(const mjData* d) { return d->qfrc_actuator; }
const double* actua_mj_data_actuator_force(const mjData* d) { return d->actuator_force; }
const double* actua_mj_data_sensordata(const mjData* d) { return d->sensordata; }
const double* actua_mj_data_ten_length(const mjData* d) { return d->ten_length; }

int actua_mj_data_solver_niter_max(const mjData* d) {
    int max_iter = 0;
    for (int i = 0; i < mjNISLAND; ++i) {
        if (d->solver_niter[i] > max_iter) {
            max_iter = d->solver_niter[i];
        }
    }
    return max_iter;
}

int actua_mj_data_warning_count(const mjData* d, int warning_idx) {
    if (d == NULL || warning_idx < 0 || warning_idx >= mjNWARNING) {
        return 0;
    }
    return d->warning[warning_idx].number;
}

int actua_mj_data_has_bad_state_warning(const mjData* d) {
    if (d == NULL) {
        return 0;
    }
    return (d->warning[mjWARN_BADQPOS].number > 0 ||
            d->warning[mjWARN_BADQVEL].number > 0 ||
            d->warning[mjWARN_BADQACC].number > 0 ||
            d->warning[mjWARN_BADCTRL].number > 0)
               ? 1
               : 0;
}

/* ---- Contact flat POD extraction ---- */

typedef struct ActuaMjContact {
    double dist;
    double pos[3];
    double normal[3];
    int geom1;
    int geom2;
    int body1;
    int body2;
    int dim;
    int exclude;
} ActuaMjContact;

int actua_mj_data_get_contact(const mjModel* m, const mjData* d, int idx, ActuaMjContact* out) {
    if (m == NULL || d == NULL || out == NULL || idx < 0 || idx >= d->ncon) {
        return 0;
    }
    const mjContact* c = &d->contact[idx];
    out->dist = (double)c->dist;
    out->pos[0] = (double)c->pos[0];
    out->pos[1] = (double)c->pos[1];
    out->pos[2] = (double)c->pos[2];
    out->normal[0] = (double)c->frame[0];
    out->normal[1] = (double)c->frame[1];
    out->normal[2] = (double)c->frame[2];
    out->geom1 = c->geom[0];
    out->geom2 = c->geom[1];
    out->body1 = (c->geom[0] >= 0 && c->geom[0] < m->ngeom) ? m->geom_bodyid[c->geom[0]] : -1;
    out->body2 = (c->geom[1] >= 0 && c->geom[1] < m->ngeom) ? m->geom_bodyid[c->geom[1]] : -1;
    out->dim = c->dim;
    out->exclude = c->exclude;
    return 1;
}

/* ---- mjSpec structural editing helpers ---- */

mjsElement* actua_mjs_spec_element(mjSpec* s) { return s ? s->element : NULL; }
mjsElement* actua_mjs_body_element(mjsBody* b) { return b ? b->element : NULL; }
mjsElement* actua_mjs_frame_element(mjsFrame* f) { return f ? f->element : NULL; }
mjsElement* actua_mjs_geom_element(mjsGeom* g) { return g ? g->element : NULL; }
mjsElement* actua_mjs_joint_element(mjsJoint* j) { return j ? j->element : NULL; }
mjsElement* actua_mjs_site_element(mjsSite* s) { return s ? s->element : NULL; }
mjsElement* actua_mjs_camera_element(mjsCamera* c) { return c ? c->element : NULL; }
mjsElement* actua_mjs_actuator_element(mjsActuator* a) { return a ? a->element : NULL; }
mjsElement* actua_mjs_equality_element(mjsEquality* eq) { return eq ? eq->element : NULL; }
mjsElement* actua_mjs_tendon_element(mjsTendon* t) { return t ? t->element : NULL; }
mjsElement* actua_mjs_key_element(mjsKey* k) { return k ? k->element : NULL; }

int actua_mjs_actuator_trntype(const mjsActuator* a) {
    return a ? (int)a->trntype : -1;
}

const char* actua_mjs_actuator_target(const mjsActuator* a) {
    if (!a || !a->target) return NULL;
    return mjs_getString(a->target);
}

int actua_mjs_tendon_wrap_count(const mjsTendon* t) {
    if (!t) return 0;
    return mjs_getWrapNum(t);
}

const char* actua_mjs_tendon_wrap_joint_name(const mjsTendon* t, int idx) {
    if (!t || idx < 0) return NULL;
    int n = mjs_getWrapNum(t);
    if (idx >= n) return NULL;
    mjsWrap* w = mjs_getWrap(t, idx);
    if (!w || w->type != mjWRAP_JOINT) return NULL;
    mjsElement* target = mjs_getWrapTarget(w);
    if (!target) return NULL;
    mjString* name = mjs_getName(target);
    return name ? mjs_getString(name) : NULL;
}

const double* actua_mjs_key_qpos(const mjsKey* k, int* out_len) {
    if (!k || !k->qpos) {
        if (out_len) *out_len = 0;
        return NULL;
    }
    return mjs_getDouble(k->qpos, out_len);
}

const double* actua_mjs_key_ctrl(const mjsKey* k, int* out_len) {
    if (!k || !k->ctrl) {
        if (out_len) *out_len = 0;
        return NULL;
    }
    return mjs_getDouble(k->ctrl, out_len);
}

void actua_mjs_equality_configure_joint(
    mjsEquality* eq,
    const char* joint1,
    const char* joint2,
    double offset,
    double multiplier
) {
    if (!eq || !joint1 || !joint2) return;
    eq->type = mjEQ_JOINT;
    eq->objtype = mjOBJ_JOINT;
    eq->active = 1;
    mjs_setString(eq->name1, joint1);
    mjs_setString(eq->name2, joint2);
    for (int i = 0; i < mjNEQDATA; ++i) {
        eq->data[i] = 0.0;
    }
    eq->data[0] = offset;
    eq->data[1] = multiplier;
}

const char* actua_mjs_element_name(mjsElement* e) {
    if (!e) return NULL;
    mjString* s = mjs_getName(e);
    return s ? mjs_getString(s) : NULL;
}

void actua_mjs_frame_set_pose(mjsFrame* f, const double pos[3], const double quat[4]) {
    if (!f) return;
    f->pos[0] = pos[0];
    f->pos[1] = pos[1];
    f->pos[2] = pos[2];
    f->quat[0] = quat[0];
    f->quat[1] = quat[1];
    f->quat[2] = quat[2];
    f->quat[3] = quat[3];
    f->alt.type = mjORIENTATION_QUAT;
}

void actua_mjs_site_set_pose(mjsSite* s, const double pos[3], const double quat[4]) {
    if (!s) return;
    s->pos[0] = pos[0];
    s->pos[1] = pos[1];
    s->pos[2] = pos[2];
    s->quat[0] = quat[0];
    s->quat[1] = quat[1];
    s->quat[2] = quat[2];
    s->quat[3] = quat[3];
    s->alt.type = mjORIENTATION_QUAT;
}

void actua_mjs_site_get_pose(const mjsSite* s, double pos[3], double quat[4]) {
    if (!s) return;
    pos[0] = s->pos[0];
    pos[1] = s->pos[1];
    pos[2] = s->pos[2];
    quat[0] = s->quat[0];
    quat[1] = s->quat[1];
    quat[2] = s->quat[2];
    quat[3] = s->quat[3];
}

void actua_mjs_camera_configure(mjsCamera* c, const double pos[3], const double quat[4], double fovy) {
    if (!c) return;
    c->pos[0] = pos[0];
    c->pos[1] = pos[1];
    c->pos[2] = pos[2];
    c->quat[0] = quat[0];
    c->quat[1] = quat[1];
    c->quat[2] = quat[2];
    c->quat[3] = quat[3];
    c->alt.type = mjORIENTATION_QUAT;
    c->fovy = fovy;
}

/* mode: 0 = position/pd, 1 = motor/torque, 2 = velocity */
const char* actua_mjs_actuator_configure(
    mjsActuator* a,
    const char* joint_name,
    int mode,
    double kp,
    double kv,
    double max_torque,
    int has_ctrl_range,
    double ctrl_min,
    double ctrl_max
) {
    if (!a || !joint_name) return "null actuator or joint_name";
    const char* err = NULL;
    if (mode == 1) {
        err = mjs_setToMotor(a);
    } else if (mode == 2) {
        err = mjs_setToVelocity(a, kv);
    } else {
        double kv_arr[1] = { kv };
        err = mjs_setToPosition(a, kp, kv_arr, NULL, NULL, 0.0);
    }
    if (err != NULL && err[0] != '\0') {
        return err;
    }
    a->trntype = mjTRN_JOINT;
    mjs_setString(a->target, joint_name);
    if (max_torque > 0.0) {
        a->forcelimited = mjLIMITED_TRUE;
        a->forcerange[0] = -max_torque;
        a->forcerange[1] = max_torque;
    }
    if (has_ctrl_range != 0 && ctrl_min < ctrl_max) {
        a->ctrllimited = mjLIMITED_TRUE;
        a->ctrlrange[0] = ctrl_min;
        a->ctrlrange[1] = ctrl_max;
    }
    return NULL;
}

int actua_mjs_joint_get_type(const mjsJoint* j) {
    return j ? (int)j->type : -1;
}

int actua_mjs_joint_get_range(const mjsJoint* j, double out[2]) {
    if (!j || !out) return 0;
    out[0] = j->range[0];
    out[1] = j->range[1];
    return (j->limited == mjLIMITED_TRUE || (j->limited == mjLIMITED_AUTO && j->range[0] < j->range[1])) ? 1 : 0;
}

void actua_mjs_body_set_pose(mjsBody* b, const double pos[3], const double quat[4]) {
    if (!b) return;
    b->pos[0] = pos[0];
    b->pos[1] = pos[1];
    b->pos[2] = pos[2];
    b->quat[0] = quat[0];
    b->quat[1] = quat[1];
    b->quat[2] = quat[2];
    b->quat[3] = quat[3];
}

void actua_mjs_geom_configure(
    mjsGeom* g,
    int geom_type,
    const double size[3],
    const double friction[3],
    double density,
    double mass,
    const float rgba[4]
) {
    if (!g) return;
    g->type = (mjtGeom)geom_type;
    g->size[0] = size[0];
    g->size[1] = size[1];
    g->size[2] = size[2];
    g->friction[0] = friction[0];
    g->friction[1] = friction[1];
    g->friction[2] = friction[2];
    if (mass > 0.0) {
        g->mass = mass;
    } else if (density > 0.0) {
        g->density = density;
    }
    g->rgba[0] = rgba[0];
    g->rgba[1] = rgba[1];
    g->rgba[2] = rgba[2];
    g->rgba[3] = rgba[3];
}

void actua_mjs_geom_set_size(mjsGeom* g, const double size[3]) {
    if (!g) return;
    g->size[0] = size[0];
    g->size[1] = size[1];
    g->size[2] = size[2];
}

void actua_mjs_joint_set_type(mjsJoint* j, int joint_type) {
    if (!j) return;
    j->type = (mjtJoint)joint_type;
}

/* ---- Bounds-checked Jacobian helpers (Phase 3 6-DoF DLS Drag-IK) ---- */

int actua_mj_jac_site(
    const mjModel* m,
    const mjData* d,
    double* jacp,
    double* jacr,
    int site
) {
    if (m == NULL || d == NULL || site < 0 || site >= m->nsite) {
        return 0;
    }
    mj_jacSite(m, d, jacp, jacr, site);
    return 1;
}

double actua_mj_geom_distance(
    const mjModel* m,
    mjData* d,
    int geom1,
    int geom2,
    double distmax,
    double fromto[6]
) {
    if (m == NULL || d == NULL || geom1 < 0 || geom1 >= m->ngeom || geom2 < 0 || geom2 >= m->ngeom) {
        return distmax;
    }
    return (double)mj_geomDistance(m, d, geom1, geom2, (mjtNum)distmax, fromto);
}

static void actua_exclude_body_pair(mjSpec* spec, const char* n1, const char* n2) {
    if (n1 == NULL || n2 == NULL || n1[0] == '\0' || n2[0] == '\0') return;
    mjsExclude* ex = mjs_addExclude(spec);
    if (ex != NULL && ex->bodyname1 != NULL && ex->bodyname2 != NULL) {
        mjs_setString(ex->bodyname1, n1);
        mjs_setString(ex->bodyname2, n2);
    }
}

static void actua_exclude_subtree_adjacent(
    mjSpec* spec,
    mjsBody* parent,
    mjsBody* grandparent,
    int depth
) {
    if (parent == NULL || depth >= 256) return;
    const char* p_name = actua_mjs_element_name(parent->element);
    const char* gp_name = (grandparent != NULL) ? actua_mjs_element_name(grandparent->element) : NULL;
    mjsElement* child_el = mjs_firstChild(parent, mjOBJ_BODY, 0);
    while (child_el != NULL) {
        mjsBody* child = mjs_asBody(child_el);
        if (child != NULL) {
            const char* c_name = actua_mjs_element_name(child->element);
            if (p_name != NULL && p_name[0] != '\0' && strcmp(p_name, "world") != 0) {
                actua_exclude_body_pair(spec, p_name, c_name);
            }
            if (gp_name != NULL && gp_name[0] != '\0' && strcmp(gp_name, "world") != 0) {
                actua_exclude_body_pair(spec, gp_name, c_name);
            }
            actua_exclude_subtree_adjacent(spec, child, parent, depth + 1);
        }
        child_el = mjs_nextChild(parent, child_el, 0);
    }
}

void actua_mjs_exclude_adjacent_bodies(mjSpec* spec) {
    if (spec == NULL) return;
    mjsBody* world = mjs_findBody(spec, "world");
    if (world == NULL) return;
    actua_exclude_subtree_adjacent(spec, world, NULL, 0);
}

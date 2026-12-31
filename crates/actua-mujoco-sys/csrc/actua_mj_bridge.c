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
#else
typedef char actua_assert_warn_inertia[(mjWARN_INERTIA == 0) ? 1 : -1];
typedef char actua_assert_warn_contactfull[(mjWARN_CONTACTFULL == 1) ? 1 : -1];
typedef char actua_assert_warn_cnstrfull[(mjWARN_CNSTRFULL == 2) ? 1 : -1];
typedef char actua_assert_warn_badqpos[(mjWARN_BADQPOS == 3) ? 1 : -1];
typedef char actua_assert_warn_badqvel[(mjWARN_BADQVEL == 4) ? 1 : -1];
typedef char actua_assert_warn_badqacc[(mjWARN_BADQACC == 5) ? 1 : -1];
typedef char actua_assert_warn_badctrl[(mjWARN_BADCTRL == 6) ? 1 : -1];
typedef char actua_assert_nwarning[(mjNWARNING == 7) ? 1 : -1];
#endif

int actua_mj_warn_inertia_idx(void) { return (int)mjWARN_INERTIA; }
int actua_mj_warn_contactfull_idx(void) { return (int)mjWARN_CONTACTFULL; }
int actua_mj_warn_cnstrfull_idx(void) { return (int)mjWARN_CNSTRFULL; }
int actua_mj_warn_badqpos_idx(void) { return (int)mjWARN_BADQPOS; }
int actua_mj_warn_badqvel_idx(void) { return (int)mjWARN_BADQVEL; }
int actua_mj_warn_badqacc_idx(void) { return (int)mjWARN_BADQACC; }
int actua_mj_warn_badctrl_idx(void) { return (int)mjWARN_BADCTRL; }
int actua_mj_nwarning_count(void) { return (int)mjNWARNING; }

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

int actua_mj_model_nq(const mjModel* m) { return m->nq; }
int actua_mj_model_nv(const mjModel* m) { return m->nv; }
int actua_mj_model_nu(const mjModel* m) { return m->nu; }
int actua_mj_model_na(const mjModel* m) { return m->na; }
int actua_mj_model_nbody(const mjModel* m) { return m->nbody; }
int actua_mj_model_njnt(const mjModel* m) { return m->njnt; }
int actua_mj_model_ngeom(const mjModel* m) { return m->ngeom; }
int actua_mj_model_nsite(const mjModel* m) { return m->nsite; }
int actua_mj_model_ncam(const mjModel* m) { return m->ncam; }
int actua_mj_model_neq(const mjModel* m) { return m->neq; }
int actua_mj_model_nmesh(const mjModel* m) { return m->nmesh; }
int actua_mj_model_nsensor(const mjModel* m) { return m->nsensor; }
int actua_mj_model_nsensordata(const mjModel* m) { return m->nsensordata; }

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
const int* actua_mj_model_body_jntnum(const mjModel* m) { return m->body_jntnum; }
const int* actua_mj_model_body_jntadr(const mjModel* m) { return m->body_jntadr; }
const int* actua_mj_model_jnt_type(const mjModel* m) { return m->jnt_type; }
const int* actua_mj_model_jnt_qposadr(const mjModel* m) { return m->jnt_qposadr; }
const int* actua_mj_model_jnt_dofadr(const mjModel* m) { return m->jnt_dofadr; }
int actua_mj_model_jnt_limited_at(const mjModel* m, int idx) {
    if (m == NULL || idx < 0 || idx >= m->njnt) return 0;
    return m->jnt_limited[idx] ? 1 : 0;
}
const double* actua_mj_model_jnt_range(const mjModel* m) { return m->jnt_range; }
const int* actua_mj_model_geom_type(const mjModel* m) { return m->geom_type; }
const int* actua_mj_model_geom_bodyid(const mjModel* m) { return m->geom_bodyid; }
double* actua_mj_model_geom_size(mjModel* m) { return m->geom_size; }
double* actua_mj_model_geom_friction(mjModel* m) { return m->geom_friction; }

/* ---- mjData scalar & array pointers ---- */

double actua_mj_data_time(const mjData* d) { return (double)d->time; }
int actua_mj_data_ncon(const mjData* d) { return d->ncon; }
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
const double* actua_mj_data_sensordata(const mjData* d) { return d->sensordata; }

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

mjsElement* actua_mjs_body_element(mjsBody* b) { return b ? b->element : NULL; }
mjsElement* actua_mjs_geom_element(mjsGeom* g) { return g ? g->element : NULL; }
mjsElement* actua_mjs_joint_element(mjsJoint* j) { return j ? j->element : NULL; }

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

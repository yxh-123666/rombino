/* occt_bridge.h - plain-C interface to the STEP / IGES import bridge.
 *
 * The DLL behind this header statically contains Open CASCADE Technology (OCCT), which is
 * licensed under the GNU LGPL 2.1 with the Open CASCADE exception 1.0. This header and the
 * bridge sources are published under the same terms so that the DLL can be rebuilt against a
 * modified OCCT (see REPORT.md, "Licensing").
 *
 * Rules of the boundary:
 *  - only C types; no C++ objects, no exceptions and no CRT-owned resources cross it;
 *  - every pointer returned by the bridge is owned by the ocb_model and stays valid until
 *    ocb_close(); the caller never frees bridge memory and the bridge never frees caller memory;
 *  - all strings are UTF-8, NUL-terminated;
 *  - lengths are in millimetres (OCCT converts the file's unit on import), angles in radians;
 *  - functions are thread-safe with respect to different models; one model must not be used
 *    from two threads at once. The progress callback can be called from a worker thread.
 */
#ifndef OCCT_BRIDGE_H
#define OCCT_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

#ifdef OCCT_BRIDGE_BUILD
#define OCB_API __declspec(dllexport)
#else
#define OCB_API __declspec(dllimport)
#endif
#define OCB_CALL __cdecl

#ifdef __cplusplus
extern "C" {
#endif

#define OCB_API_VERSION 1u

typedef struct ocb_model ocb_model; /* opaque */

typedef enum ocb_status {
  OCB_OK = 0,
  OCB_E_ARGUMENT = 1,  /* null pointer, bad struct_size, index out of range */
  OCB_E_IO = 2,        /* file cannot be opened or read */
  OCB_E_FORMAT = 3,    /* not STEP / IGES, or the file cannot be parsed */
  OCB_E_EMPTY = 4,     /* parsed, but no shape could be transferred */
  OCB_E_CANCELLED = 5, /* the progress callback asked to stop */
  OCB_E_NO_MEMORY = 6, /* std::bad_alloc / Standard_OutOfMemory */
  OCB_E_INTERNAL = 7,  /* OCCT raised an exception; see ocb_last_error */
  OCB_E_CRASH = 8      /* a hardware exception (access violation, stack overflow, ...) was caught;
                          the process state is not trustworthy any more - exit the helper process */
} ocb_status;

typedef enum ocb_format { OCB_FORMAT_AUTO = 0, OCB_FORMAT_STEP = 1, OCB_FORMAT_IGES = 2 } ocb_format;

typedef enum ocb_phase {
  OCB_PHASE_READ = 0,     /* parsing the file text; fraction = bytes consumed / file size */
  OCB_PHASE_TRANSFER = 1, /* building B-rep shapes from entities, incl. shape healing */
  OCB_PHASE_MESH = 2,     /* triangulation */
  OCB_PHASE_EXTRACT = 3   /* copying triangles, normals, edges into the result */
} ocb_phase;

/* Return non-zero to cancel. Called at most about every 30 ms; fraction is 0..1 within the phase. */
typedef int(OCB_CALL* ocb_progress_fn)(void* user, int phase, double fraction);

enum {
  OCB_FLAG_PARALLEL_MESH = 1u << 0,  /* mesh faces on OCCT's thread pool */
  OCB_FLAG_NO_EDGES = 1u << 1,       /* skip edge polylines */
  OCB_FLAG_NO_HEALING = 1u << 2,     /* skip OCCT's ShapeFix pass during transfer (faster, less tolerant) */
  OCB_FLAG_EXACT_PROPS = 1u << 3,    /* diagnostics: also compute exact B-rep area / volume / box per mesh */
  OCB_FLAG_NO_MESH = 1u << 4,        /* diagnostics: read + transfer only */
  OCB_FLAG_TRANSLATE_SEH = 1u << 5,  /* call OSD::SetSignal(): hardware exceptions become OCCT exceptions,
                                        also on mesh worker threads. Process-wide; use in a helper process. */
  OCB_FLAG_JOIN_FACES = 1u << 7,     /* IGES: join the loose surfaces that touch, and make solids of closed ones */
  OCB_FLAG_RELATIVE_DEFLECTION = 1u << 6 /* linear_deflection is a fraction of each part's box diagonal-ish
                                            size (OCCT "relative" mode) instead of millimetres */
};

typedef enum ocb_mesh_algo {
  OCB_MESH_ALGO_AUTO = 0,      /* the bridge's recommended choice: currently Delabella (see REPORT.md) */
  OCB_MESH_ALGO_WATSON = 1,    /* OCCT's default Delaunay triangulator (BRepMesh_Delaun) */
  OCB_MESH_ALGO_DELABELLA = 2  /* OCCT's second triangulator (Delabella, MIT licence, part of TKMesh) */
} ocb_mesh_algo;

typedef struct ocb_options {
  uint32_t struct_size;       /* sizeof(ocb_options) */
  uint32_t flags;             /* OCB_FLAG_* */
  int32_t format;             /* ocb_format */
  uint32_t mesh_threads;      /* 0 = OCCT default pool size (all logical processors) */
  double linear_deflection;   /* > 0: millimetres (or a fraction when OCB_FLAG_RELATIVE_DEFLECTION).
                                 < 0: |value| x the box diagonal of the whole model, e.g. -0.001.
                                 0: automatic = 0.001 x the box diagonal */
  double angular_deflection;  /* radians; <= 0 selects 0.35 (20 degrees) */
  ocb_progress_fn progress;   /* may be NULL */
  void* progress_user;
  const wchar_t* temp_dir;    /* used only for IGES from memory (OCCT has no IGES stream reader); NULL = %TEMP% */
  double min_size;            /* shortest triangle edge BRepMesh may create while refining a face.
                                 0: OCCT default = 0.1 x linear deflection (recommended, bounds the work per face).
                                 > 0: millimetres. < 0: no limit (1e-7 mm) - can stall for minutes on bad faces */
  int32_t mesh_algo;          /* ocb_mesh_algo: triangulator of the main pass. A face it leaves without
                                 triangles is retried with the other one, then split / re-meshed (see .cpp) */
  uint32_t reserved;
} ocb_options;

typedef struct ocb_info {
  uint32_t struct_size;
  uint32_t format;            /* ocb_format actually used */
  uint32_t mesh_count;        /* unique part geometries */
  uint32_t node_count;        /* product-structure nodes (assemblies + part instances) */
  uint32_t instance_count;    /* nodes that reference a mesh */
  uint32_t root_count;        /* free shapes in the document */
  uint64_t triangle_count;    /* sum over meshes (each unique geometry counted once) */
  uint64_t instanced_triangle_count; /* sum over instances - what a renderer draws */
  uint64_t vertex_count;
  uint64_t face_count;        /* B-rep faces in unique geometries */
  uint64_t face_no_mesh_count;/* faces with a real area left without triangles (after the retry) */
  uint64_t face_repaired_count;/* faces BRepMesh failed on that the per-face retry meshed */
  uint64_t edge_count;
  uint64_t entity_count;      /* entities in the STEP / IGES model */
  double bbox_min[3], bbox_max[3]; /* world box of all instances, from mesh vertices, mm */
  double file_unit_to_mm;     /* 1 file length unit expressed in mm (25.4 for inch files); 0 if unknown */
  double linear_deflection_used; /* mm (absolute) or fraction (relative) */
  double seconds_read, seconds_transfer, seconds_mesh, seconds_extract;
  const char* schema;         /* e.g. "AP214IS", "AP242DIS", "IGES 5.3" style text from the file; may be "" */
  const char* file_unit_name; /* e.g. "millimetre", "inch"; may be "" */
  uint32_t colored_face_count;/* faces carrying their own colour */
  uint32_t colored_node_count;/* nodes carrying a colour */
  uint32_t transfer_fail_count; /* entities whose transfer reported a failure */
  uint32_t transfer_warning_count;
  uint32_t external_file_ref_count; /* STEP DOCUMENT_FILE entities: parts kept in other files. They are
                                       never opened (see REPORT.md, security); such parts come out empty. */
  uint32_t face_incomplete_count; /* faces with triangles but visibly incomplete: fewer triangles than
                                     the face's own nodes require (T < N - 2) and a triangle area more
                                     than 10 % away from the exact face area. Such a face has holes. */
  uint32_t face_degenerate_count; /* faces without triangles whose exact area is below 1e-6 mm2: there is
                                     nothing to draw, they are not counted in face_no_mesh_count */
  double face_no_mesh_area;       /* mm2: exact area of the faces counted in face_no_mesh_count */
  double face_incomplete_area;    /* mm2: exact area of the faces counted in face_incomplete_count */
} ocb_info;

typedef struct ocb_face_range {
  uint32_t first_index;  /* into indices */
  uint32_t index_count;  /* 0 when the face could not be meshed */
  uint32_t first_vertex; /* vertices of this face are contiguous */
  uint32_t vertex_count;
  float rgba[4];         /* linear RGB + alpha, valid when has_color */
  uint32_t has_color;
  uint32_t reserved;
} ocb_face_range;

typedef struct ocb_mesh {
  uint32_t struct_size;
  uint32_t vertex_count;
  uint32_t triangle_count;
  uint32_t face_count;
  uint32_t edge_count;
  uint32_t edge_point_count;
  const float* positions;       /* 3 * vertex_count, part-local mm */
  const float* normals;         /* 3 * vertex_count, unit length */
  const uint32_t* indices;      /* 3 * triangle_count, counter-clockwise seen from outside */
  const ocb_face_range* faces;  /* face_count */
  const float* edge_points;     /* 3 * edge_point_count */
  const uint32_t* edge_offsets; /* edge_count + 1; polyline i = points [edge_offsets[i], edge_offsets[i+1]) */
  float bbox_min[3], bbox_max[3]; /* from vertices and edge points */
  const char* name;             /* product / shape name of the prototype */
  uint32_t solid_count;         /* TopAbs_SOLID sub-shapes */
  uint32_t face_no_mesh_count;
  /* filled only with OCB_FLAG_EXACT_PROPS (otherwise has_exact = 0) */
  uint32_t has_exact;
  uint32_t face_repaired_count; /* faces meshed by the per-face retry */
  double exact_area;            /* BRepGProp::SurfaceProperties */
  double exact_volume;          /* BRepGProp::VolumeProperties, meaningful when solid_count > 0 */
  double exact_bbox_min[3], exact_bbox_max[3]; /* BRepBndLib::AddOptimal on the geometry */
  uint32_t face_incomplete_count; /* see ocb_info */
  uint32_t reserved;
} ocb_mesh;

typedef struct ocb_node {
  uint32_t struct_size;
  int32_t parent;          /* -1 for roots */
  int32_t mesh;            /* -1 for assembly nodes */
  uint32_t has_color;
  float rgba[4];           /* inherited instance / product colour; a face colour overrides it */
  double local[16];        /* transform relative to the parent */
  double world[16];        /* transform to world. Column-major: p' = M * p, translation in [12..14] */
  const char* name;        /* instance name if present, otherwise the product name */
  const char* product_name;/* name of the referred product */
  uint32_t depth;
  uint32_t visible;        /* 0 when hidden by a layer / invisibility flag */
} ocb_node;

/* Library --------------------------------------------------------------------------------- */
OCB_API uint32_t OCB_CALL ocb_api_version(void);
OCB_API const char* OCB_CALL ocb_occt_version(void);    /* e.g. "8.0.2" */
OCB_API void OCB_CALL ocb_default_options(ocb_options* opt); /* sets struct_size and viewing defaults */
OCB_API const char* OCB_CALL ocb_status_text(int status);

/* Import ---------------------------------------------------------------------------------- */
/* On failure *out is NULL unless a message is available: then *out is a model that only
 * carries ocb_last_error() and must still be closed. */
OCB_API int OCB_CALL ocb_open_file(const wchar_t* path, const ocb_options* opt, ocb_model** out);
OCB_API int OCB_CALL ocb_open_memory(const void* data, size_t size, const ocb_options* opt, ocb_model** out);
OCB_API void OCB_CALL ocb_close(ocb_model* model);
OCB_API const char* OCB_CALL ocb_last_error(const ocb_model* model);

/* Result ---------------------------------------------------------------------------------- */
OCB_API int OCB_CALL ocb_get_info(const ocb_model* model, ocb_info* info);
OCB_API int OCB_CALL ocb_get_mesh(const ocb_model* model, uint32_t index, ocb_mesh* mesh);
OCB_API int OCB_CALL ocb_get_node(const ocb_model* model, uint32_t index, ocb_node* node);

#ifdef __cplusplus
}
#endif
#endif /* OCCT_BRIDGE_H */

use crate::sys;
use crate::util::MrcalError;
use std::ffi::CString;
use std::fmt;
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::ptr::NonNull;
use std::sync::{Mutex, PoisonError};

/// mrcal's cameramodel parser (`cameramodel-parser.re`) keeps its re2c tag pointers
/// in file-level statics, so two threads parsing at once corrupt each other's token
/// bounds (bogus parse errors, or a segfault from a garbage-sized stack array).
/// Every call into the parser must hold this lock.
static PARSER_LOCK: Mutex<()> = Mutex::new(());

/// Loads and stores an mrcal `.cameramodel` for further use.
pub struct CameraModel {
    pub(crate) handle: NonNull<sys::mrcal_cameramodel_VOID_t>,
    /// `None` if the model was built in memory.
    path: Option<PathBuf>,
}

/// Lens models that can be built from parameters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Lens {
    /// `[fx, fy, cx, cy]`
    Pinhole([f64; 4]),
    /// `[fx, fy, cx, cy, k1, k2, p1, p2, k3]`
    Opencv5([f64; 9]),
}

impl Lens {
    fn parts(&self) -> (sys::mrcal_lensmodel_type_t, &[f64]) {
        match self {
            Self::Pinhole(p) => (sys::mrcal_lensmodel_type_t_MRCAL_LENSMODEL_PINHOLE, p),
            Self::Opencv5(p) => (sys::mrcal_lensmodel_type_t_MRCAL_LENSMODEL_OPENCV5, p),
        }
    }
}

impl CameraModel {
    /// Builds a model from its parameters. `rt_cam_ref` is a Rodrigues rotation followed by a
    /// translation, taking points from the reference frame to the camera frame.
    pub fn from_parts(
        lens: &Lens,
        imagersize: [u32; 2],
        rt_cam_ref: [f64; 6],
    ) -> Result<Self, MrcalError> {
        let (lens_type, params) = lens.parts();

        if imagersize.contains(&0) {
            return Err(MrcalError::Other("imager size must be nonzero".into()));
        }
        if !params.iter().chain(&rt_cam_ref).all(|x| x.is_finite()) {
            return Err(MrcalError::Other("parameters must be finite".into()));
        }
        // every lens starts with fx, fy
        if params[0] <= 0.0 || params[1] <= 0.0 {
            return Err(MrcalError::Other("focal lengths must be positive".into()));
        }

        // SAFETY: plain C data (integers, floats and a union of configs), so all-zero is valid.
        let mut lensmodel: sys::mrcal_lensmodel_t = unsafe { std::mem::zeroed() };
        lensmodel.type_ = lens_type;

        // catches a mismatch between `Lens` and the linked mrcal
        let expected = unsafe { sys::mrcal_lensmodel_num_params(&raw const lensmodel) };
        if usize::try_from(expected) != Ok(params.len()) {
            return Err(MrcalError::Other(format!(
                "expected {expected} lens parameters, got {}",
                params.len()
            )));
        }

        // The parameters sit directly after the fixed-size header.
        let header_size = size_of::<sys::mrcal_cameramodel_VOID_t>();
        let num_bytes = header_size + size_of_val(params);

        // must use libc's allocator because mrcal frees the model
        let raw = unsafe { libc::calloc(1, num_bytes) }.cast::<sys::mrcal_cameramodel_VOID_t>();
        let mut handle = NonNull::new(raw).expect("out of memory building CameraModel");

        // SAFETY: the allocation is zeroed (valid for the header), aligned by calloc, unaliased,
        // and has room for `params` after the header. The trailing write goes through `raw`
        // because a reference to the header isn't allowed to reach past it.
        unsafe {
            let model = handle.as_mut();
            model.rt_cam_ref = rt_cam_ref;
            let intrinsics = model.__bindgen_anon_1.i.as_mut();
            intrinsics.imagersize = imagersize;
            intrinsics.lensmodel = lensmodel;

            std::ptr::copy_nonoverlapping(
                params.as_ptr(),
                raw.cast::<u8>().add(header_size).cast::<f64>(),
                params.len(),
            );
        }

        let model = Self { handle, path: None };
        debug_assert_eq!(
            model.intrinsics_ptr().cast::<u8>(),
            unsafe { raw.cast::<u8>().add(header_size) }.cast_const(),
            "parameters must directly follow the header"
        );
        Ok(model)
    }

    /// Loads a `.cameramodel` from disk.
    pub fn read_from_file(path: impl AsRef<Path>) -> Result<Self, MrcalError> {
        let c_path = CString::new(path.as_ref().as_os_str().as_bytes())?;

        let model = {
            // the lock guards no data, so a poisoned lock is still safe to reuse
            let _parser_guard = PARSER_LOCK.lock().unwrap_or_else(PoisonError::into_inner);
            unsafe { sys::mrcal_read_cameramodel_file(c_path.as_ptr()) }
        };

        if model.is_null() {
            return Err(MrcalError::Other(format!(
                "could not load cameramodel: {}",
                path.as_ref().display(),
            )));
        }

        // model was checked for NULL (failure to load) before this, so unwrapping is fine
        Ok(Self {
            handle: NonNull::new(model).unwrap(),
            path: Some(PathBuf::from(path.as_ref())),
        })
    }

    /// Exposes the underlying lens model contained in the camera model.
    pub(crate) fn lensmodel(&self) -> &sys::mrcal_lensmodel_t {
        let model = unsafe { self.handle.as_ref() };
        let intrinsics = unsafe { model.__bindgen_anon_1.i.as_ref() };

        &intrinsics.lensmodel
    }

    /// Exposes the underlying intrinsics array contained in the camera model.
    ///
    /// The number of intrinsics varies from model to model so the raw pointer is
    /// returned instead of a slice.
    pub(crate) fn intrinsics_ptr(&self) -> *const f64 {
        let model = unsafe { self.handle.as_ref() };
        let intrinsics = unsafe { model.__bindgen_anon_1.i.as_ref() };

        intrinsics.intrinsics.as_ptr()
    }

    /// Image dimensions `[width, height]`, in pixels, that the model was calibrated at.
    pub fn imagersize(&self) -> [u32; 2] {
        let model = unsafe { self.handle.as_ref() };
        let intrinsics = unsafe { model.__bindgen_anon_1.i.as_ref() };

        intrinsics.imagersize
    }

    /// Projects points in the camera frame to pixels.
    ///
    /// Only the direction of a point matters, so `[x / z, y / z, 1.0]` gives the same pixel as
    /// `[x, y, z]`. Points outside the field of view give undefined pixels, not errors.
    pub fn project(&self, points: &[[f64; 3]]) -> Result<Vec<[f64; 2]>, MrcalError> {
        // the arrays are passed to mrcal as its own point types
        const {
            assert!(size_of::<[f64; 3]>() == size_of::<sys::mrcal_point3_t>());
            assert!(align_of::<[f64; 3]>() == align_of::<sys::mrcal_point3_t>());
            assert!(size_of::<[f64; 2]>() == size_of::<sys::mrcal_point2_t>());
            assert!(align_of::<[f64; 2]>() == align_of::<sys::mrcal_point2_t>());
        }

        let count = i32::try_from(points.len())
            .map_err(|_| MrcalError::Other("too many points to project".into()))?;
        let mut pixels = vec![[0.0; 2]; points.len()];

        // SAFETY: both buffers hold `count` points with mrcal's layout, the gradients are optional,
        // and the intrinsics match the lens model because they come from the same camera model.
        let ok = unsafe {
            sys::mrcal_project(
                pixels.as_mut_ptr().cast(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                points.as_ptr().cast(),
                count,
                self.lensmodel(),
                self.intrinsics_ptr(),
            )
        };

        if ok {
            Ok(pixels)
        } else {
            Err(MrcalError::Other("could not project points".into()))
        }
    }

    /// Exposes the underlying reference frame contained in the camera model.
    pub(crate) fn rt_cam_ref(&self) -> &[f64; 6] {
        let model = unsafe { self.handle.as_ref() };
        &model.rt_cam_ref
    }
}

impl fmt::Debug for CameraModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // just log the path that this cameramodel was loaded from
        fmt::Debug::fmt(&self.path, f)
    }
}

impl Drop for CameraModel {
    fn drop(&mut self) {
        let mut ptr = self.handle.as_ptr();
        unsafe { sys::mrcal_free_cameramodel(&raw mut ptr) };
    }
}

impl Clone for CameraModel {
    fn clone(&self) -> Self {
        // ported from mrcal upstream: mrcal_cameramodel_clone
        let num_intrinsics = unsafe { sys::mrcal_lensmodel_num_params(self.lensmodel()) };
        let num_intrinsics =
            usize::try_from(num_intrinsics).expect("valid model has positive parameter count");
        let num_bytes =
            size_of::<sys::mrcal_cameramodel_VOID_t>() + num_intrinsics * size_of::<f64>();

        // must use libc malloc for parity with Drop implementation
        let dst = unsafe { libc::malloc(num_bytes) }.cast::<sys::mrcal_cameramodel_VOID_t>();
        let dst = NonNull::new(dst).expect("out of memory cloning CameraModel");
        unsafe {
            std::ptr::copy_nonoverlapping(
                self.handle.as_ptr().cast::<u8>(),
                dst.as_ptr().cast::<u8>(),
                num_bytes,
            )
        };

        Self {
            handle: dst,
            path: self.path.clone(),
        }
    }
}

unsafe impl Send for CameraModel {}
unsafe impl Sync for CameraModel {}

#[cfg(test)]
mod tests {
    use super::*;

    const P: [f64; 9] = [
        645.0, 644.0, 642.0, 365.0, -0.055, 0.066, -0.0005, 0.0005, -0.021,
    ];
    const RT: [f64; 6] = [0.001, -0.002, 0.003, -0.059, 0.0001, 0.0002];

    #[test]
    fn opencv5_projects_and_survives_file_roundtrip() {
        let m = CameraModel::from_parts(&Lens::Opencv5(P), [1280, 720], RT).unwrap();
        let (x, y) = (0.6_f64, -0.3_f64);
        let r = x * x + y * y;
        let f = 1.0 + P[4] * r + P[5] * r * r + P[8] * r * r * r;
        let u = P[0] * (x * f + 2.0 * P[6] * x * y + P[7] * (r + 2.0 * x * x)) + P[2];
        let v = P[1] * (y * f + P[6] * (r + 2.0 * y * y) + 2.0 * P[7] * x * y) + P[3];
        let q = m.project(&[[x, y, 1.0]]).unwrap()[0];
        assert!(
            (q[0] - u).abs() < 1e-9 && (q[1] - v).abs() < 1e-9,
            "{q:?} vs {u},{v}"
        );

        let path = std::env::temp_dir().join("from_parts.cameramodel");
        let c = CString::new(path.as_os_str().as_bytes()).unwrap();
        assert!(unsafe {
            sys::mrcal_write_cameramodel_file(c.as_ptr(), m.clone().handle.as_ptr())
        });
        let back = CameraModel::read_from_file(&path).unwrap();
        assert_eq!(back.imagersize(), [1280, 720]);
        for (a, b) in back.rt_cam_ref().iter().zip(RT) {
            assert!((a - b).abs() < 1e-9);
        }
        let q2 = back.project(&[[x, y, 1.0]]).unwrap()[0];
        assert!((q[0] - q2[0]).abs() < 1e-6 && (q[1] - q2[1]).abs() < 1e-6);
    }

    #[test]
    fn projects_several_points() {
        let m = CameraModel::from_parts(&Lens::Pinhole([100.0, 200.0, 10.0, 20.0]), [64, 48], RT)
            .unwrap();

        assert_eq!(
            m.project(&[[0.5, 0.25, 1.0], [0.0, 0.0, 3.0], [1.0, 0.5, 2.0]])
                .unwrap(),
            [[60.0, 70.0], [10.0, 20.0], [60.0, 70.0]]
        );
        assert!(m.project(&[]).unwrap().is_empty());
    }

    #[test]
    fn rejects_bad_input() {
        assert!(CameraModel::from_parts(&Lens::Pinhole([0.0; 4]), [1280, 720], RT).is_err());
        assert!(
            CameraModel::from_parts(&Lens::Pinhole([f64::NAN, 1.0, 0.0, 0.0]), [1280, 720], RT)
                .is_err()
        );
        assert!(
            CameraModel::from_parts(&Lens::Pinhole([1.0, 1.0, 0.0, 0.0]), [0, 720], RT).is_err()
        );
        assert!(
            CameraModel::from_parts(&Lens::Pinhole([1.0, 1.0, 0.0, 0.0]), [1280, 720], RT).is_ok()
        );
    }
}

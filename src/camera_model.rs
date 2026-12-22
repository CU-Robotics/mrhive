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
    path: PathBuf,
}

impl CameraModel {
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
            path: PathBuf::from(path.as_ref()),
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

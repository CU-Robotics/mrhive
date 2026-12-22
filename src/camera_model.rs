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

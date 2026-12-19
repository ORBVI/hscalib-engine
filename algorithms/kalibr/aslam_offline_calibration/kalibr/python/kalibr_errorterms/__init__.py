import aslam_cv_backend #needed for errorterm base class wrapper

# Standalone builds keep the extension inside this package. Fall back to the
# historical catkin layout, where the extension was installed globally.
try:
    from .libkalibr_errorterms_python import *
except ImportError:
    from libkalibr_errorterms_python import *

use std::f64::consts::TAU;
use truck_base::tolerance::TOLERANCE;

/// How far rounded trims may move a point of a conic.
pub(crate) const TRIM_AGREEMENT: f64 = TOLERANCE * 0.01;

/// Bounds how far rounding moves the points of a conic trimmed to `range` by its parameters, with
/// axes no longer than `radius`.
///
/// Unwrapping an end by one binary64 turn, the two cuts of a reversed arc and its reflection
/// `lo + hi - t` add up to at most 7.35 roundings of values up to `|a| + |b| + TAU`, each by half
/// an epsilon. This charges eight.
pub(crate) fn trim_error(radius: f64, (a, b): (f64, f64)) -> f64 {
    radius * 4.0 * f64::EPSILON * (a.abs() + b.abs() + TAU)
}

/// Attribute of STEP part
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PartAttrs {
    /// id of part
    pub id: String,
    /// name of part
    pub name: String,
    /// description of part
    pub description: String,
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_from {
	($(impl From<&$refed: ty> for $converted: ty {
		$from_func: item
	})*) => {
		$(impl From<&$refed> for $converted {
			$from_func
		}
		impl From<$refed> for $converted {
			fn from(x: $refed) -> Self { Self::from(&x) }
		})*
	};
}

#[doc(hidden)]
#[macro_export]
macro_rules! impl_try_from {
	($(impl TryFrom<&$refed: ty> for $converted: ty {
		$try_from_func: item
	})*) => {
		$(impl TryFrom<&$refed> for $converted {
            type Error = ExpressParseError;
			$try_from_func
		}
		impl TryFrom<$refed> for $converted {
            type Error = ExpressParseError;
            fn try_from(x: $refed) -> Result<Self, ExpressParseError> { Self::try_from(&x) }
		})*
	};
}

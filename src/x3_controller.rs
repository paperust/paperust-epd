//! Which controller drives the panel of an X3: the choice stored in settings (an override and the
//! cache of an earlier probe), else the probe. Port of `X3ControllerPolicy` of the C++ firmware;
//! the tests are those of `X3ControllerPolicyTest`.

use crate::probe::Verdict;

/// Stored values of the override and the cache.
pub const STORED_AUTO: u8 = 0;
pub const STORED_UC8253: u8 = 1;
pub const STORED_UC8279_X3: u8 = 2;
/// Version of the cache; older caches came from a probe that no longer decides.
pub const CACHE_VERSION: u8 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Controller {
    Uc8253,
    Uc8279X3,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    X4Default,
    Override,
    Cache,
    Probe,
    Fallback,
}

impl Source {
    /// The name in the log, as `controllerSelectionSourceName`.
    pub fn name(self) -> &'static str {
        match self {
            Source::X4Default => "x4-default",
            Source::Override => "override",
            Source::Cache => "cache",
            Source::Probe => "probe",
            Source::Fallback => "fallback",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decision {
    /// `false`: nothing stored decides, the probe must.
    pub resolved: bool,
    pub controller: Controller,
    pub source: Source,
    /// The probe's answer is to be stored as `stored_value` in the cache.
    pub write_cache: bool,
    pub stored_value: u8,
    pub invalid_override: bool,
    pub invalid_cache: bool,
}

impl Default for Decision {
    fn default() -> Self {
        Self {
            resolved: false,
            controller: Controller::Uc8253,
            source: Source::Fallback,
            write_cache: false,
            stored_value: STORED_AUTO,
            invalid_override: false,
            invalid_cache: false,
        }
    }
}

fn stored(controller: Controller, source: Source) -> Decision {
    Decision { resolved: true, controller, source, ..Decision::default() }
}

/// `resolveStoredX3Controller`: an override wins, then a cache of the current version.
pub fn resolve_stored(override_value: u8, cache_value: u8, cache_version: u8) -> Decision {
    match override_value {
        STORED_UC8253 => return stored(Controller::Uc8253, Source::Override),
        STORED_UC8279_X3 => return stored(Controller::Uc8279X3, Source::Override),
        _ => {}
    }
    let invalid_override = override_value != STORED_AUTO;
    let unresolved = Decision { invalid_override, ..Decision::default() };
    if cache_value == STORED_AUTO {
        return unresolved;
    }
    if cache_version != CACHE_VERSION {
        return Decision { invalid_cache: true, ..unresolved };
    }
    let controller = match cache_value {
        STORED_UC8253 => Controller::Uc8253,
        STORED_UC8279_X3 => Controller::Uc8279X3,
        _ => return Decision { invalid_cache: true, ..unresolved },
    };
    Decision { invalid_override, ..stored(controller, Source::Cache) }
}

/// `resolveProbedX3Controller`: a clear answer is used and cached; an unclear one falls back to
/// UC8253 for this boot only.
pub fn resolve_probed(verdict: Verdict) -> Decision {
    let probed = |controller, stored_value| Decision {
        resolved: true,
        controller,
        source: Source::Probe,
        write_cache: true,
        stored_value,
        ..Decision::default()
    };
    match verdict {
        Verdict::Uc8279Confirmed => probed(Controller::Uc8279X3, STORED_UC8279_X3),
        Verdict::Uc8253StableDefault => probed(Controller::Uc8253, STORED_UC8253),
        Verdict::Inconclusive => Decision { resolved: true, ..Decision::default() },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stored_choices_as_in_cpp() {
        let decision = resolve_stored(STORED_AUTO, STORED_AUTO, CACHE_VERSION);
        assert!(!decision.resolved && !decision.invalid_override && !decision.invalid_cache);

        let decision = resolve_stored(STORED_UC8279_X3, STORED_UC8253, CACHE_VERSION);
        assert!(decision.resolved);
        assert_eq!((decision.controller, decision.source), (Controller::Uc8279X3, Source::Override));
        assert_eq!(resolve_stored(STORED_UC8253, STORED_UC8279_X3, 0).controller, Controller::Uc8253);

        let decision = resolve_stored(STORED_AUTO, STORED_UC8253, CACHE_VERSION);
        assert!(decision.resolved);
        assert_eq!((decision.controller, decision.source), (Controller::Uc8253, Source::Cache));
        let decision = resolve_stored(STORED_AUTO, STORED_UC8279_X3, CACHE_VERSION);
        assert!(decision.resolved);
        assert_eq!(decision.controller, Controller::Uc8279X3);

        for controller in [STORED_UC8253, STORED_UC8279_X3] {
            let decision = resolve_stored(STORED_AUTO, controller, 1);
            assert!(!decision.resolved && decision.invalid_cache, "an old cache needs the probe");
        }

        let decision = resolve_stored(9, STORED_UC8253, CACHE_VERSION);
        assert!(decision.invalid_override && decision.resolved);
        assert_eq!(decision.controller, Controller::Uc8253);

        let decision = resolve_stored(STORED_AUTO, 9, CACHE_VERSION);
        assert!(!decision.resolved && decision.invalid_cache);
    }

    #[test]
    fn probed_choices_as_in_cpp() {
        let decision = resolve_probed(Verdict::Uc8279Confirmed);
        assert!(decision.resolved && decision.write_cache);
        assert_eq!((decision.controller, decision.stored_value), (Controller::Uc8279X3, STORED_UC8279_X3));

        let decision = resolve_probed(Verdict::Uc8253StableDefault);
        assert!(decision.write_cache);
        assert_eq!((decision.controller, decision.stored_value), (Controller::Uc8253, STORED_UC8253));

        let decision = resolve_probed(Verdict::Inconclusive);
        assert!(decision.resolved && !decision.write_cache);
        assert_eq!((decision.controller, decision.source), (Controller::Uc8253, Source::Fallback));

        let names: Vec<_> = [Source::X4Default, Source::Override, Source::Cache, Source::Probe, Source::Fallback]
            .map(Source::name)
            .into();
        assert_eq!(names, ["x4-default", "override", "cache", "probe", "fallback"]);
    }
}

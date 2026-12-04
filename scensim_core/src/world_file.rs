//! The world a bridge names in `LoadWorld` for a Lanelet2 map on a simulator: the map's
//! `<simulator>/world.yaml` (scensim issue 210). The bridge (scenario_world_bridge's remote
//! backend) and the conformance checker (`scensim_world_check`) both take it from here, so
//! the checker loads the world a scenario run would. Moved unchanged from the bridge.

use std::path::{Path, PathBuf};

use serde::Deserialize;

use crate::map_resolver::{load_map_origin, map_dir_of};

/// `<map dir>/<simulator>/world.yaml`: the simulator's world for a Lanelet2 map. Absent: the
/// server's default world (a flat ground plane; CARLA: the town the directory names) with
/// the map frame as the world frame.
#[derive(Debug, Clone, Default, PartialEq, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct WorldFile {
    /// The world, as the server names it: a USD stage (relative to the map directory or
    /// absolute, after `${VAR}`, `$VAR` and a leading `~` are expanded), a CARLA town. Empty:
    /// the server's default. `usd` is its older name, read as one of roadmap 080's data-format
    /// exceptions (as `FILE_TOKENS`): the published CARLA-town map datasets write it (their
    /// `<Town>/isaac/world.yaml`, `usd: .../Town01/Town01_physics.usda`). Published data,
    /// not a setting, so it is accepted rather than refused.
    #[serde(alias = "usd")]
    pub world: String,
    /// Prims a body rests on (terrain, road surface): contacts with them are not reported.
    pub ground_paths: Vec<String>,
    /// Where the world's origin sits in the map frame, m.
    pub map_origin: [f64; 3],
    /// The world server's, not the bridge's (roadmap 091 W13, design components-and-stages.md
    /// 3.1): an authored stage, whose own ground attributes the world server reads. Accepted
    /// here so the bridge does not refuse an authored map's world file; otherwise unused.
    pub authored: bool,
    /// The world server's, not the bridge's (roadmap 091 W14): the map's evidence files (the
    /// raw scan), hashed into the run's record. Accepted, unused, as `authored`.
    pub evidence: Vec<String>,
}

impl WorldFile {
    /// Where a map's world file is for the simulator `name`, under its map directory.
    pub fn subpath(name: &str) -> PathBuf {
        Path::new(name).join("world.yaml")
    }

    /// The world for the map at `lanelet2_map_path` on simulator `name`, and where it was
    /// read from (`None`: the default). A file that does not parse is an error, not a silent
    /// default. CARLA's maps may instead carry only `carla/map_origin.yaml` (the older file).
    pub fn for_map(name: &str, lanelet2_map_path: &str) -> eyre::Result<(Self, Option<PathBuf>)> {
        Self::for_map_with(name, lanelet2_map_path, |v| std::env::var(v).ok())
    }

    /// `for_map`, with the world path's variables taken from `var` (tests).
    fn for_map_with(
        name: &str,
        lanelet2_map_path: &str,
        var: impl Fn(&str) -> Option<String>,
    ) -> eyre::Result<(Self, Option<PathBuf>)> {
        let map_dir = map_dir_of(Path::new(lanelet2_map_path));
        let path = map_dir.join(Self::subpath(name));
        if !path.exists() {
            let mut world = Self::default();
            let origin = map_dir.join(name).join("map_origin.yaml");
            if origin.exists() {
                let o = load_map_origin(&map_dir)?;
                world.map_origin = [o.x, o.y, o.z];
                return Ok((world, Some(origin)));
            }
            return Ok((world, None));
        }
        let text = std::fs::read_to_string(&path)
            .map_err(|e| eyre::eyre!("read {}: {e}", path.display()))?;
        let mut world: Self = serde_yaml::from_str(&text)
            .map_err(|e| eyre::eyre!("parse {}: {e}", path.display()))?;
        // Variables and `~` first (`${SCENSIM_CARLA_USD}/Town01/...`; a published file's
        // `${SWB_CARLA_USD}` is a data-format token for it, `FILE_TOKENS`), so an expanded path is
        // never taken for one beside the map.
        world.world = expand_path(&world.world, var)
            .map_err(|e| eyre::eyre!("{}: world: {e}", path.display()))?;
        // A world named by a path beside the map is resolved against the map directory.
        if !world.world.is_empty() && Path::new(&world.world).is_relative() {
            let beside = map_dir.join(&world.world);
            if beside.exists() || world.world.contains('/') {
                world.world = beside.to_string_lossy().into_owned();
            }
        }
        Ok((world, Some(path)))
    }
}

/// The variable that names the CARLA USD set's root (the stack sets it).
const CARLA_USD_ENV: &str = "SCENSIM_CARLA_USD";

/// Tokens of published world files that are data-format names, not settings: each is
/// expanded from the variable it maps to, and is never read from the environment itself
/// (roadmap 080's data-format exceptions). The map datasets published before the rename
/// write `${SWB_CARLA_USD}/<Town>/...`. Mirrors the Isaac world server's
/// `scensim_isaac_world/names.py` (`CARLA_USD_FILE_TOKEN`, listed in `renamed.py`).
const FILE_TOKENS: &[(&str, &str)] = &[("SWB_CARLA_USD", CARLA_USD_ENV)];

/// A path with its `${VAR}` and `$VAR` replaced by `var(VAR)` and a leading `~` (alone or
/// before `/`) by `HOME`. A data-format token (`FILE_TOKENS`) is replaced by the variable it
/// maps to. A variable that is unset is an error naming it (for a token, the variable it
/// maps to); a `$` not followed by a name stays as it is.
fn expand_path(text: &str, var: impl Fn(&str) -> Option<String>) -> Result<String, String> {
    let lookup = |name: &str| {
        let name = FILE_TOKENS
            .iter()
            .find(|(token, _)| *token == name)
            .map_or(name, |(_, to)| *to);
        var(name).ok_or_else(|| format!("${{{name}}} is not set"))
    };
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    if rest == "~" || rest.starts_with("~/") {
        out.push_str(&lookup("HOME")?);
        rest = &rest[1..];
    }
    let is_name = |c: char| c.is_ascii_alphanumeric() || c == '_';
    while let Some(i) = rest.find('$') {
        out.push_str(&rest[..i]);
        let after = &rest[i + 1..];
        if let Some(braced) = after.strip_prefix('{') {
            let Some(end) = braced.find('}') else {
                return Err(format!("unclosed ${{ in {text:?}"));
            };
            let name = &braced[..end];
            if name.is_empty() || !name.chars().all(is_name) {
                return Err(format!("${{{name}}} is not a variable name"));
            }
            out.push_str(&lookup(name)?);
            rest = &braced[end + 1..];
        } else {
            let len = after
                .char_indices()
                .find(|&(j, c)| !(is_name(c) && !(j == 0 && c.is_ascii_digit())))
                .map_or(after.len(), |(j, _)| j);
            if len == 0 {
                out.push('$');
            } else {
                out.push_str(&lookup(&after[..len])?);
            }
            rest = &after[len..];
        }
    }
    out.push_str(rest);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_world_file_names_the_world_beside_the_map() {
        let dir = std::env::temp_dir().join(format!("scensim-world-file-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("isaac")).unwrap();
        std::fs::create_dir_all(dir.join("carla")).unwrap();
        let map = dir.join("lanelet2_map.osm");
        let map = map.to_string_lossy();
        assert_eq!(
            WorldFile::for_map("isaac", &map).unwrap(),
            (WorldFile::default(), None)
        );
        // `usd` is the older name of `world`.
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "usd: isaac/field.usd\nground_paths: [/World/env/terrain]\nmap_origin: [1.0, 2.0, 3.0]\n",
        )
        .unwrap();
        let (w, from) = WorldFile::for_map("isaac", &map).unwrap();
        assert_eq!(from, Some(dir.join("isaac/world.yaml")));
        assert_eq!(w.world, dir.join("isaac/field.usd").to_string_lossy());
        assert_eq!(w.ground_paths, vec!["/World/env/terrain".to_string()]);
        assert_eq!(w.map_origin, [1.0, 2.0, 3.0]);
        // an authored field's keys are the world server's (roadmap 091 W13, W14): accepted
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "usd: field.usda\nauthored: true\nevidence: [scan/field.e57]\n",
        )
        .unwrap();
        let (w, _) = WorldFile::for_map("isaac", &map).unwrap();
        assert!(w.authored);
        assert_eq!(w.evidence, vec!["scan/field.e57".to_string()]);
        std::fs::write(dir.join("isaac/world.yaml"), "usd: x\nsky: blue\n").unwrap();
        assert!(WorldFile::for_map("isaac", &map).is_err());
        // CARLA: a town by name stays a name; the older map_origin.yaml still gives the origin.
        std::fs::write(dir.join("carla/map_origin.yaml"), "x: 5.0\ny: 6.0\n").unwrap();
        let (w, _) = WorldFile::for_map("carla", &map).unwrap();
        assert_eq!((w.world.as_str(), w.map_origin), ("", [5.0, 6.0, 0.0]));
        std::fs::write(dir.join("carla/world.yaml"), "world: Town10HD\n").unwrap();
        let (w, _) = WorldFile::for_map("carla", &map).unwrap();
        assert_eq!(w.world, "Town10HD");
        // A variable is expanded before the path is resolved: absolute after expansion, it is
        // not joined to the map directory.
        std::fs::write(dir.join("isaac/world.yaml"), "usd: ${HOME}/w.usd\n").unwrap();
        let (w, _) = WorldFile::for_map("isaac", &map).unwrap();
        assert_eq!(w.world, format!("{}/w.usd", std::env::var("HOME").unwrap()));
        // An unset one is an error naming it.
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "world: ${SCENSIM_TEST_SURELY_UNSET_VAR}/Town01/x.usd\n",
        )
        .unwrap();
        let e = WorldFile::for_map("isaac", &map).unwrap_err().to_string();
        assert!(e.contains("SCENSIM_TEST_SURELY_UNSET_VAR"), "{e}");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_world_path_expands_variables_and_home() {
        let var = |name: &str| match name {
            "SCENSIM_CARLA_USD" => Some("/data/carla-usd".to_string()),
            "HOME" => Some("/home/u".to_string()),
            "REL" => Some("worlds".to_string()),
            _ => None,
        };
        let x = |s: &str| expand_path(s, var);
        assert_eq!(
            x("${SCENSIM_CARLA_USD}/Town01/Town01.usd").unwrap(),
            "/data/carla-usd/Town01/Town01.usd"
        );
        assert_eq!(
            x("$SCENSIM_CARLA_USD/T.usd").unwrap(),
            "/data/carla-usd/T.usd"
        );
        assert_eq!(x("~/w.usd").unwrap(), "/home/u/w.usd");
        assert_eq!(x("~").unwrap(), "/home/u");
        // `~` elsewhere, a `$` before no name, and plain names stay as they are.
        assert_eq!(x("a~b/~c").unwrap(), "a~b/~c");
        assert_eq!(x("cost$/x$").unwrap(), "cost$/x$");
        assert_eq!(x("$1x").unwrap(), "$1x");
        assert_eq!(x("Town10HD").unwrap(), "Town10HD");
        assert_eq!(x("").unwrap(), "");
        // A relative expansion stays relative (resolved against the map dir afterwards).
        assert_eq!(x("$REL/f.usd").unwrap(), "worlds/f.usd");
        // Unset: an error naming the variable, in either spelling.
        assert!(x("${NOPE}/a").unwrap_err().contains("NOPE"));
        assert!(x("$NOPE/a").unwrap_err().contains("NOPE"));
        assert!(x("${SCENSIM_CARLA_USD").is_err());
        assert!(x("${}/a").is_err());
    }

    #[test]
    fn a_published_world_files_old_usd_token_is_expanded_from_scensim_carla_usd() {
        // The map datasets published before roadmap 080 write `${SWB_CARLA_USD}`: a data-format
        // token, expanded from SCENSIM_CARLA_USD, never read from the environment by its own name.
        let with = |pairs: &'static [(&'static str, &'static str)]| {
            move |name: &str| {
                pairs
                    .iter()
                    .find(|(k, _)| *k == name)
                    .map(|(_, v)| v.to_string())
            }
        };
        let set = with(&[("SCENSIM_CARLA_USD", "/data/carla-usd")]);
        assert_eq!(
            expand_path("${SWB_CARLA_USD}/Town01/Town01_physics.usda", set).unwrap(),
            "/data/carla-usd/Town01/Town01_physics.usda"
        );
        assert_eq!(
            expand_path("$SWB_CARLA_USD/T.usd", set).unwrap(),
            "/data/carla-usd/T.usd"
        );
        // Unset: the error names the variable to set, not the token.
        let e = expand_path("${SWB_CARLA_USD}/Town01/x.usd", with(&[])).unwrap_err();
        assert!(e.contains("SCENSIM_CARLA_USD"), "{e}");
        assert!(!e.contains("SWB_"), "{e}");
        // An SWB_CARLA_USD in the environment does not stand in for it (no shims).
        let old_only = with(&[("SWB_CARLA_USD", "/old/carla-usd")]);
        let e = expand_path("${SWB_CARLA_USD}/Town01/x.usd", old_only).unwrap_err();
        assert!(e.contains("SCENSIM_CARLA_USD"), "{e}");
    }

    #[test]
    fn a_world_file_with_the_old_usd_token_resolves_through_scensim_carla_usd() {
        let dir = std::env::temp_dir().join(format!("scensim-world-token-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("isaac")).unwrap();
        let map = dir.join("lanelet2_map.osm");
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "usd: ${SWB_CARLA_USD}/Town01/Town01_physics.usda\nmap_origin: [0.0, 0.0, 0.0]\n",
        )
        .unwrap();
        let var = |name: &str| (name == "SCENSIM_CARLA_USD").then(|| "/data/carla-usd".to_string());
        let (w, _) = WorldFile::for_map_with("isaac", &map.to_string_lossy(), var).unwrap();
        assert_eq!(w.world, "/data/carla-usd/Town01/Town01_physics.usda");
        let e = WorldFile::for_map_with("isaac", &map.to_string_lossy(), |_| None)
            .unwrap_err()
            .to_string();
        assert!(
            e.contains("SCENSIM_CARLA_USD") && !e.contains("SWB_"),
            "{e}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Issue 210: Town01 on both simulators, as the published maps name it, is the world the
    /// bridge sends and so the one conformance loads.
    #[test]
    fn town01_on_both_simulators() {
        let dir = std::env::temp_dir().join(format!("scensim-world-town01-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("isaac")).unwrap();
        std::fs::create_dir_all(dir.join("carla")).unwrap();
        let map = dir.join("lanelet2_map.osm").to_string_lossy().into_owned();
        let var = |name: &str| (name == "SCENSIM_CARLA_USD").then(|| "/data/carla-usd".to_string());
        assert_eq!(
            WorldFile::for_map_with("isaac", &map, var).unwrap(),
            (WorldFile::default(), None)
        );
        std::fs::write(
            dir.join("isaac/world.yaml"),
            "world: ${SWB_CARLA_USD}/Town01/Town01_physics.usda\n",
        )
        .unwrap();
        std::fs::write(dir.join("carla/world.yaml"), "world: Town01\n").unwrap();
        let (isaac, from) = WorldFile::for_map_with("isaac", &map, var).unwrap();
        assert_eq!(isaac.world, "/data/carla-usd/Town01/Town01_physics.usda");
        assert_eq!(from, Some(dir.join("isaac/world.yaml")));
        let (carla, _) = WorldFile::for_map_with("carla", &map, var).unwrap();
        assert_eq!(carla.world, "Town01");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

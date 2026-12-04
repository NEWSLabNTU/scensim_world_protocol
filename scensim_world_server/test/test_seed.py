"""A run's world seed (scensim #29): `LoadWorld` carries the sample record's world seed
(`seed`, when `has_seed`), and `LoadWorldReply` says what the server applied: `seed`, and
`seed_source` "run" (the request's), "config" (its own, the request had none) or "none" (it
draws nothing at random); empty from a server that does not say. The run's seed wins over a
server's config. The shell hands the request to `World.load`, which returns that report."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from scensim_world_server import protocol as pb  # noqa: E402
from scensim_world_server.server import WorldServer  # noqa: E402
from test_server import Clock, FakeWorld, call, hello  # noqa: E402

CONFIG_SEED = 42


class SeedWorld(FakeWorld):
    """Seeds its randomness from the run's seed, else from its config's."""

    def load(self, world, ground_paths, signals=(), request=None):
        super().load(world, ground_paths, signals, request)
        if request is not None and request.has_seed:
            return {"seed": request.seed, "seed_source": "run"}
        return {"seed": CONFIG_SEED, "seed_source": "config"}


class Seed(unittest.TestCase):
    def serve(self, world):
        s = WorldServer(world, lease_seconds=15, clock=Clock(), is_gone=lambda c: False)
        hello(s)
        return s

    def test_the_runs_seed_reaches_the_world_and_is_reported(self):
        s = self.serve(SeedWorld())
        r = call(s, load_world=pb.LoadWorld(seed=7, has_seed=True))
        self.assertTrue(r.ok, r.error)
        self.assertEqual((r.load_world.seed, r.load_world.seed_source), (7, "run"))

    def test_seed_zero_is_a_seed(self):
        s = self.serve(SeedWorld())
        r = call(s, load_world=pb.LoadWorld(seed=0, has_seed=True))
        self.assertEqual((r.load_world.seed, r.load_world.seed_source), (0, "run"))

    def test_without_one_the_world_says_its_own(self):
        s = self.serve(SeedWorld())
        r = call(s, load_world=pb.LoadWorld())
        self.assertEqual((r.load_world.seed, r.load_world.seed_source), (CONFIG_SEED, "config"))

    def test_a_world_that_does_not_say_reports_nothing(self):
        s = self.serve(FakeWorld())
        r = call(s, load_world=pb.LoadWorld(seed=7, has_seed=True))
        self.assertTrue(r.ok, r.error)
        self.assertEqual(r.load_world.seed_source, "")

    def test_a_report_with_another_source_is_refused(self):
        class Bad(FakeWorld):
            def load(self, world, ground_paths, signals=(), request=None):
                super().load(world, ground_paths, signals, request)
                return {"seed": 1, "seed_source": "dice"}
        r = call(self.serve(Bad()), load_world=pb.LoadWorld())
        self.assertFalse(r.ok)
        self.assertIn("seed_source", r.error)


if __name__ == "__main__":
    unittest.main()

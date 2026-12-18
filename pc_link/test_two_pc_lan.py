"""Deterministic two-PC simulation tests. No ROS, device or socket access."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from parcel_store import decode, encode, sha
from rehearse_dual_home import hello
from rehearse_signals import FULL_OBJECTS, coordinator, demo, reporting_step, simulate
from two_pc_lan import GROUP, INSPECTION, NERO, PANDA, PairBus, endpoints


class PairTests(unittest.TestCase):
    def test_two_addresses_only(self):
        config = {INSPECTION: "192.168.10.12", PANDA: "192.168.10.13"}
        self.assertEqual(endpoints(config, INSPECTION), tuple(config.values()))
        config[NERO] = "unused"
        self.assertEqual(endpoints(config, PANDA), ("192.168.10.13", "192.168.10.12"))
        with self.assertRaises(ValueError):
            endpoints(config, NERO)
        for wrong in ("192.168.10.12", "172.16.0.1", "172.16.0.2", "127.0.0.1"):
            with self.subTest(address=wrong), self.assertRaises(ValueError):
                endpoints(dict(config, panda=wrong), INSPECTION)

    def test_local_nero_never_publishes(self):
        args = SimpleNamespace(role=INSPECTION, trial="testing", home_only=False, timeout=5,
                               sim_delay=0, unavailable=None)
        node = Mock()
        bus = PairBus(node, Mock(), SimpleNamespace, args)
        self.assertEqual(set(bus.pubs), {PANDA})
        self.assertEqual(node.create_subscription.call_count, 1)
        topic = node.create_subscription.call_args.args[1]
        self.assertEqual(topic, f"/parcel/simulation/{GROUP}/testing/panda_to_inspection")
        with patch("rehearse_dual_home.log"):
            bus.send(hello(bus, NERO))
            reply = bus.receive(float("inf"))
        self.assertEqual((reply["source"], reply["event"]), (NERO, "APP_READY"))
        bus.pubs[PANDA].publish.assert_not_called()

    def test_panda_is_required_even_when_nero_is_local(self):
        trial = demo(objects=FULL_OBJECTS)
        with patch("rehearse_signals.time.monotonic", side_effect=[1, 20]):
            with self.assertRaisesRegex(ValueError, "missing a peer"):
                coordinator(Mock(), Mock(), SimpleNamespace, "unit", trial, local_nero=True)
        self.assertFalse(trial.seen)

    def test_full_trial_needs_only_real_panda_replies(self):
        inspection = demo(objects=FULL_OBJECTS)
        panda = demo(objects=FULL_OBJECTS)
        seen = []
        node = Mock()

        def publish(message):
            frame = decode(message.data)
            if frame["last"] is not None:
                self.assertEqual(panda.accept(frame["last"]), "accepted")
            self.assertEqual(frame["state"], panda.summary())
            step = reporting_step(panda)
            report = simulate(panda) if step and step.source == PANDA else None
            callback = node.create_subscription.call_args.args[2]
            callback(SimpleNamespace(data=encode(dict(seen=sha(message.data), report=report))))

        node.create_publisher.return_value.publish.side_effect = publish
        coordinator(node, Mock(), SimpleNamespace, "unit", inspection,
                    on_event=lambda e: seen.append(e["event"]), local_nero=True)
        self.assertEqual(node.create_subscription.call_count, 1)
        self.assertEqual(node.create_subscription.call_args.args[1], "unit/panda")
        self.assertEqual(panda.summary(), inspection.summary())
        self.assertEqual(inspection.summary()["pallet_count"], 22)
        self.assertEqual(seen.count("INDEX_DONE"), 23)
        for name in ("PREPARE_NEXT", "INPUT_READY", "SPIN_VERIFIED", "PANDA_PLACED"):
            self.assertEqual(seen.count(name), 22)
        self.assertEqual(sum(a == "SPIN_START" and b == "NERO_PICKED" for a, b in zip(seen, seen[1:])), 21)
        self.assertNotIn("PREPARE_NEXT", seen[seen.index("FEED_CLOSED"):])
        self.assertEqual(seen[-1], "TABLE_DRAINED")


if __name__ == "__main__":
    unittest.main()

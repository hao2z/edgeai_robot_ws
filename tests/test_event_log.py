import tempfile
from pathlib import Path
import unittest
import warnings
from edgeai_autonomy.event_log import JsonlTail


class EventLogTests(unittest.TestCase):
    def test_partial_record_retried_and_complete_records_not_repeated(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'events.jsonl';tail=JsonlTail(p)
            self.assertEqual(tail.poll(),[])
            p.write_bytes(b'{"state":"ready"}\n{"state":"hand')
            self.assertEqual(tail.poll(),[{'state':'ready'}])
            self.assertEqual(tail.poll(),[])
            with p.open('ab') as f:f.write(b'over"}\n')
            self.assertEqual(tail.poll(),[{'state':'handover'}])
            self.assertEqual(tail.poll(),[])

    def test_split_utf8_waits_for_newline(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'events.jsonl';tail=JsonlTail(p)
            data='{"state":"完成"}\n'.encode()
            p.write_bytes(data[:12]);self.assertEqual(tail.poll(),[])
            with p.open('ab') as f:f.write(data[12:])
            self.assertEqual(tail.poll(),[{'state':'完成'}])

    def test_corrupt_complete_line_is_reported_without_stopping_reader(self):
        with tempfile.TemporaryDirectory() as temp:
            p=Path(temp)/'events.jsonl';tail=JsonlTail(p)
            p.write_bytes(b'{bad}\n{"state":"completed"}\n')
            with warnings.catch_warnings(record=True) as notices:
                warnings.simplefilter('always')
                self.assertEqual(tail.poll(),[{'state':'completed'}])
            self.assertEqual(len(notices),1)
            self.assertTrue(p.with_suffix('.read_errors.log').exists())
            self.assertEqual(tail.poll(),[])


if __name__=='__main__':unittest.main()

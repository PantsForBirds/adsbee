#!/usr/bin/env python3
"""Tests of check_static_init.py. Run: python3 firmware/scripts/test_check_static_init.py"""
import unittest

from check_static_init import find_problems

SERVER_HH = """
class Server {
   public:
    Dictionary& dictionary = NewDictionary();
    int Count() { return other.count; }
};
extern Server server;
"""


def problems(**files):
    return [(name, line, obj) for name, line, obj, _, _ in
            find_problems({name.replace("__", "."): text for name, text in files.items()})]


class CheckStaticInit(unittest.TestCase):
    def test_reference_copied_from_another_files_global(self):
        # The ESP32 restart loop: reporting.cpp's globals can be initialized before main.cpp's server.
        found = problems(server__hh=SERVER_HH, main__cpp="Server server = Server();\n",
                         reporting__cpp="#include \"server.hh\"\n\nDictionary& dictionary = server.dictionary;\n")
        self.assertEqual(found, [("reporting.cpp", 3, "server")])

    def test_constructor_argument_and_function_local_static(self):
        found = problems(server__hh=SERVER_HH, main__cpp="Server server;\n",
                         a__cpp="Reporter reporter(server.dictionary.altitude);\n",
                         b__cpp="Dictionary& dictionary = Server::GetDictionary();\nvoid F() { static int n = server.Count(); }\n")
        self.assertEqual(found, [("a.cpp", 1, "server")])

    def test_order_within_one_file(self):
        header = "struct Board { int pin = 3; };\nextern Board board;\n"
        self.assertEqual(problems(board__hh=header, main__cpp="Board board;\nLED led = LED(board.pin);\n"), [])
        self.assertEqual(problems(board__hh=header, main__cpp="LED led = LED(board.pin);\nBoard board;\n"),
                         [("main.cpp", 1, "board")])

    def test_default_member_initializers_run_where_the_global_is(self):
        header = ("struct Board { int pin = 3; };\nextern Board board;\n"
                  "class Radio {\n   public:\n    struct Config {\n        int pin = board.pin;\n    };\n    Config config_;\n};\n"
                  "class Device {\n    Radio radio_;\n};\n")
        self.assertEqual(problems(board__hh=header, main__cpp="Board board;\nDevice device;\n"), [])
        self.assertEqual(problems(board__hh=header, main__cpp="Board board;\n", device__cpp="Device device;\n"),
                         [("board.hh", 6, "board")])

    def test_products_are_separate(self):
        files = {"adsbee_1090/pico/application/main.cc": "Server server;\nint n = server.count;\n",
                 "adsbee_1090/pico/application/server.hh": SERVER_HH,
                 "adsbee_1090/esp/main/other.cpp": "int n = server.count;\n"}
        self.assertEqual(find_problems(files), [])

    def test_comments_strings_lambdas_and_marked_lines(self):
        files = dict(server__hh=SERVER_HH, main__cpp="Server server;\n")
        self.assertEqual(problems(**files, a__cpp="// int n = server.count;\nconst char* s = \"server.count\";\n"
                                                  "auto f = [] { return server.count; };\n"
                                                  "int m = server.count;  // static-init-ok: a constant\n"), [])


if __name__ == "__main__":
    unittest.main()

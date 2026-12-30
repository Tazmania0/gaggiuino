# Easy Nextion Library

This project uses a local MIT-licensed derivative of EasyNextionLibrary at
[1272a6d](https://github.com/Zer0-bit/EasyNextionLibrary/tree/1272a6de37f8aec60bd28941e2d96dc5f5613d0b).
It keeps the controller and scales-calibration serial commands and uses one
receive parser for Nextion replies and the project's `# 02 P/T id` events.

Run the host transport tests with a C++17 compiler from the project root.

```powershell
g++ -std=c++17 -Ilib/EasyNextionLibrary/tests -Ilib/EasyNextionLibrary/src lib/EasyNextionLibrary/tests/transport_test.cpp lib/EasyNextionLibrary/src/EasyNextionLibrary.cpp lib/EasyNextionLibrary/src/NextionFrameParser.cpp -o nextion-transport-test.exe
./nextion-transport-test.exe
```

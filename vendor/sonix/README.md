# Sonix Flash read library

Unmodified Linux x86_64 SDK library copied from the existing user SDK:
`~/Desktop/KSQ_Gripper/gripper_version1/sightac_sdk-main/api_new/libSonixCamera.so`.
SHA256: `f016ba98f81a7acdb1c33dcbfa5de9b756bee671df8c3d6c9a7506170d95063c`.
Only Init, SerialFlashRead and UnInit are bound. Capture remains on the existing libuvc path.
Other OS/architectures require their matching vendor library and backend; they do not load this ELF library.

-----BEGIN PGP SIGNED MESSAGE-----
Hash: SHA512

Format: 3.0 (quilt)
Source: openarm-can
Binary: libopenarm-can1, libopenarm-can-dev, python3-openarm-can, openarm-can-utils
Architecture: any
Version: 1.4.1-1.ubuntu24.04.1
Maintainer: "Enactic, Inc." <openarm@enactic.ai>
Homepage: https://docs.openarm.dev/
Standards-Version: 4.6.0
Vcs-Browser: https://github.com/enactic/openarm_can
Vcs-Git: https://github.com/enactic/openarm_can.git
Build-Depends: cmake, debhelper-compat (= 13), dh-sequence-python3, libcli11-dev, nanobind-dev, ninja-build, pybuild-plugin-pyproject, python3-all-dev, python3-pathspec, python3-pyproject-metadata, python3-scikit-build-core
Package-List:
 libopenarm-can-dev deb libdevel optional arch=any
 libopenarm-can1 deb libs optional arch=any
 openarm-can-utils deb libs optional arch=any
 python3-openarm-can deb libs optional arch=any
Checksums-Sha1:
 5138581edf7e1042a4e651d067ad4ead2d6d4707 438394 openarm-can_1.4.1.orig.tar.gz
 08f7b3a8ba52d4b8de7bed4b93b176a80a03adcb 2596 openarm-can_1.4.1-1.ubuntu24.04.1.debian.tar.xz
Checksums-Sha256:
 57e0af1c564292eca6c46b148c8e775bcc5ac073acd3f3cece703c3d968194a4 438394 openarm-can_1.4.1.orig.tar.gz
 8eb27f73ac906451ab43e4798d5e2ff6fd22d6c522af9f4e9c989404e3bce067 2596 openarm-can_1.4.1-1.ubuntu24.04.1.debian.tar.xz
Files:
 11d72b52119d30a25513a405cfa1ec95 438394 openarm-can_1.4.1.orig.tar.gz
 63d35caf3e56641c5cfd373b37d94794 2596 openarm-can_1.4.1-1.ubuntu24.04.1.debian.tar.xz

-----BEGIN PGP SIGNATURE-----

iHUEARYKAB0WIQQNL81gcEHNtpaV8XaTTF1GScfgNQUCatbaGwAKCRCTTF1GScfg
NdlGAQCKXUh1zN+e7l3cSoVzF7vp18UUCGpsnCrnEQoLynuDvgD/TFyqHkQ/B5u8
Qd+axtBtrShf96jDDF9tTIoOWhZH7g8=
=PJz0
-----END PGP SIGNATURE-----

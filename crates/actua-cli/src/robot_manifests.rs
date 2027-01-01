// Copyright 2026 Actua Contributors
// SPDX-License-Identifier: Apache-2.0

//! Pinned SHA-256 file manifests for `actua fetch-robot`.
//! Upstream: https://github.com/google-deepmind/mujoco_menagerie @ 75baad4273c9baa79bbafd158a96098831a96b3a

pub const MENAGERIE_COMMIT_SHA: &str = "75baad4273c9baa79bbafd158a96098831a96b3a";

pub struct RobotFileEntry {
    pub rel_path: &'static str,
    pub sha256: &'static str,
}

pub const MANIFEST_FRANKA_EMIKA_PANDA: &[RobotFileEntry] = &[
    RobotFileEntry {
        rel_path: "CHANGELOG.md",
        sha256: "282ad32b9d0db6b9f355bf03a339cc73d38cdafe43120adfb3bf2aed47d393d8",
    },
    RobotFileEntry {
        rel_path: "LICENSE",
        sha256: "a6cba85bc92e0cff7a450b1d873c0eaa2e9fc96bf472df0247a26bec77bf3ff9",
    },
    RobotFileEntry {
        rel_path: "README.md",
        sha256: "e12684556d0154bdf2a9e77e7009ed680cd06ca89904f9e6303050f9fe59300c",
    },
    RobotFileEntry {
        rel_path: "assets/finger_0.obj",
        sha256: "215098c0fcdf7192f6c503a37cf49e3efecf8a9e1320f02b17c5584d89cc5b2c",
    },
    RobotFileEntry {
        rel_path: "assets/finger_1.obj",
        sha256: "cf239e9aca26bba09dbbf1c544c47d87cfc9a2f0637c8bb786af750b6d4eca44",
    },
    RobotFileEntry {
        rel_path: "assets/hand.stl",
        sha256: "94493e94f30fe940f2c8ca2f155c3bbe67bbff406d3edf5e261670d2f0f6e2ed",
    },
    RobotFileEntry {
        rel_path: "assets/hand_0.obj",
        sha256: "b94aab901086f85df04c019b30f43bf9aa23a7ad0443ec80a8c14662a41cabd2",
    },
    RobotFileEntry {
        rel_path: "assets/hand_1.obj",
        sha256: "cd76f7494bb314406a1819c46eb826ee254894f87235714f604a470653d9badb",
    },
    RobotFileEntry {
        rel_path: "assets/hand_2.obj",
        sha256: "e0f44a71712afa5b98eb20355eff17763d3e2e19f459b2bef19abed3727e64b3",
    },
    RobotFileEntry {
        rel_path: "assets/hand_3.obj",
        sha256: "a431a06d99e88a1b322b3122a01424ee7704daeaad0bc343b90b9604f014ad0c",
    },
    RobotFileEntry {
        rel_path: "assets/hand_4.obj",
        sha256: "21f96ef6a8de082e41b1ea9834f1043de359e5d60305541bcb63539581f53bff",
    },
    RobotFileEntry {
        rel_path: "assets/link0.stl",
        sha256: "dfc6d94330de8ddb005b311bfdba9f3b8e1aa7c256b71592ee7ff32cb9a9a5aa",
    },
    RobotFileEntry {
        rel_path: "assets/link0_0.obj",
        sha256: "6b9f41a4c203540daaeb7a33cc3d0d6c6a32dc8bba187074eeaf97b3e36b3f9c",
    },
    RobotFileEntry {
        rel_path: "assets/link0_1.obj",
        sha256: "57673d2ee2a9db2e10c8986ae57c56a7c39c012b60fd26d7d8549553b664a5ed",
    },
    RobotFileEntry {
        rel_path: "assets/link0_10.obj",
        sha256: "c9198b9d8534d628d097b0f2b239bb30343353182df098ce0d9db6bc13326848",
    },
    RobotFileEntry {
        rel_path: "assets/link0_11.obj",
        sha256: "f0adec78d6677b7799d25121981270e8bfe119b5c18d08a91ee37a54ad75f65c",
    },
    RobotFileEntry {
        rel_path: "assets/link0_2.obj",
        sha256: "1ca435a2a87a9608a146a47955724d43dd7ce10fc3dd3018800aa98f8ba86e05",
    },
    RobotFileEntry {
        rel_path: "assets/link0_3.obj",
        sha256: "3e9c6334d2b3b47944af3458ee5f20519abc20fe7ee23063bb53405ccab28046",
    },
    RobotFileEntry {
        rel_path: "assets/link0_4.obj",
        sha256: "215d25789704936120f119c0bc1cc7f68516dd3f8f1df61457b71acac3873f26",
    },
    RobotFileEntry {
        rel_path: "assets/link0_5.obj",
        sha256: "9361b104e93743045107aa5b15fb1a0835ba9c1f355aae71f56403cf6a9c33f6",
    },
    RobotFileEntry {
        rel_path: "assets/link0_7.obj",
        sha256: "2dc0b8ebbbc80e4c065d71e195adbc384f673438641fac82b07b801b4d2837cb",
    },
    RobotFileEntry {
        rel_path: "assets/link0_8.obj",
        sha256: "3b8c436999db5586b8eb47bed2b0aa7de6993868b2681b4c04246eeac42fdb7a",
    },
    RobotFileEntry {
        rel_path: "assets/link0_9.obj",
        sha256: "45178f97d2b5da6bce11f610212c4ef7d08c73db33a4fc38e1b7f66b93d023f5",
    },
    RobotFileEntry {
        rel_path: "assets/link1.obj",
        sha256: "51091e776b16babdbe2f3849b5c041f921d1f11dd94ac19a0f1c81abf496fbae",
    },
    RobotFileEntry {
        rel_path: "assets/link1.stl",
        sha256: "e41a39a94108fcf56aacff603fc91ec80541f4c1af17b51a0de5617f5566e6d2",
    },
    RobotFileEntry {
        rel_path: "assets/link2.obj",
        sha256: "5c9f8e715de52c3eb71b475de35993b3b96081e02abea9f28c414768877fc59b",
    },
    RobotFileEntry {
        rel_path: "assets/link2.stl",
        sha256: "370f7605a0fae3529db169ded50f52f171024aa792d4d773bc84197301f6a039",
    },
    RobotFileEntry {
        rel_path: "assets/link3.stl",
        sha256: "0a8d638b9349c6c0eefc4e888636ac4838c4b27170f18a51699321118af709c1",
    },
    RobotFileEntry {
        rel_path: "assets/link3_0.obj",
        sha256: "ce2da87f51708e11b189249d41401065dabe89a06e251185a06cef4d5ff27178",
    },
    RobotFileEntry {
        rel_path: "assets/link3_1.obj",
        sha256: "2880b7753a7173f38fa87ee21da4dfc7fa7be46fbe07bac5aef9e128513cb118",
    },
    RobotFileEntry {
        rel_path: "assets/link3_2.obj",
        sha256: "670cff81ae84693769ca4ae658c154cf909d81167e7c8d22b70ea977f2504efa",
    },
    RobotFileEntry {
        rel_path: "assets/link3_3.obj",
        sha256: "30ede0c812efd0e0b767d134a4eae0b84e0fa407bb6325a5a555e0569b3a3ffd",
    },
    RobotFileEntry {
        rel_path: "assets/link4.stl",
        sha256: "0180ebb5772ec9840cb049750cffb29a9ddc90311752a16ea34757782ef9e48d",
    },
    RobotFileEntry {
        rel_path: "assets/link4_0.obj",
        sha256: "443bf6d178177cf347951ecf107ccd10ca444e605e375b67304579e5f948806f",
    },
    RobotFileEntry {
        rel_path: "assets/link4_1.obj",
        sha256: "ca935ec7cc8b3f0e86aa079c76b0b3bf593b1e9830bab0fa7131ac51577c74f0",
    },
    RobotFileEntry {
        rel_path: "assets/link4_2.obj",
        sha256: "c89caf26d379c35bb9e191ee2d91d09ab29ecc792b48d8bc10b39e5b38222175",
    },
    RobotFileEntry {
        rel_path: "assets/link4_3.obj",
        sha256: "1495d17f45bdb230cf58b0beef9da4e8c9cfe76a3d2d38da89017efe5e093136",
    },
    RobotFileEntry {
        rel_path: "assets/link5_0.obj",
        sha256: "a3238b8f2af0f2eb66d9fe63dc5d41ac52d5d38507241b5ed10e3cb019ab3e71",
    },
    RobotFileEntry {
        rel_path: "assets/link5_1.obj",
        sha256: "9d994bbf83ec241e301b5197a6846da13f2a4a0582edb2c0f76962c5549649d6",
    },
    RobotFileEntry {
        rel_path: "assets/link5_2.obj",
        sha256: "83b4ffe9f772cd7fe182e98640650eebc899aaf01842656574b0416c90dd40a4",
    },
    RobotFileEntry {
        rel_path: "assets/link5_collision_0.obj",
        sha256: "3e5aa75fb13f193555c3dfb999df91d81df25006a5c3af5338297d78137c129b",
    },
    RobotFileEntry {
        rel_path: "assets/link5_collision_1.obj",
        sha256: "87cd8f621071df010f774cbde789282b8463840dfe704f8bdfa2e29be0142e15",
    },
    RobotFileEntry {
        rel_path: "assets/link5_collision_2.obj",
        sha256: "823ab6c8f7b1d79e0844fa071d82a03499ff68e34fddb1ba3451032c22736040",
    },
    RobotFileEntry {
        rel_path: "assets/link6.stl",
        sha256: "20b768e99a0e0440b5754dcca108016434e57937cc356acd9c352ccd3cb27f77",
    },
    RobotFileEntry {
        rel_path: "assets/link6_0.obj",
        sha256: "0504c70ebf1b284ee8faae7dcb896b8830bc672a6552015dd5dbd121fa031fb9",
    },
    RobotFileEntry {
        rel_path: "assets/link6_1.obj",
        sha256: "45f7ca77695198b6d86ec2417ad4e42e6275044f0f96266699ee8e1057757ac1",
    },
    RobotFileEntry {
        rel_path: "assets/link6_10.obj",
        sha256: "365f26c21d10332cab8d8704645cb46930c30b3085956f2d097498c793f24db4",
    },
    RobotFileEntry {
        rel_path: "assets/link6_11.obj",
        sha256: "8ae61e08b3ad064f25bbf03b22e59cc15d65883b5a7ce92711aff29df2493901",
    },
    RobotFileEntry {
        rel_path: "assets/link6_12.obj",
        sha256: "f28d1bfd62b0244ffd19fb35fe9edefdf583d3c9167db944e87185d919e1d021",
    },
    RobotFileEntry {
        rel_path: "assets/link6_13.obj",
        sha256: "0a55fa92dccb261d07200e6565fca4c850fd17f0c1ecf38821c0b97d51796c7d",
    },
    RobotFileEntry {
        rel_path: "assets/link6_14.obj",
        sha256: "750ae3ee4781e62e3a045c662195247b03f6642b05aa93104f08258e5f6eba26",
    },
    RobotFileEntry {
        rel_path: "assets/link6_15.obj",
        sha256: "5999c1c2497a004a7c4bbe034cdf13744f839d85ae7a11b1bc386c48a3e642e6",
    },
    RobotFileEntry {
        rel_path: "assets/link6_16.obj",
        sha256: "551d7a8b37c53e7a152d008b4e36992e5b5abe74a4be18b57ee6319c27def09f",
    },
    RobotFileEntry {
        rel_path: "assets/link6_2.obj",
        sha256: "e54eee4d8232947ee8af65afd5a067e09dac2da6e7e585cb1dccb65496457da0",
    },
    RobotFileEntry {
        rel_path: "assets/link6_3.obj",
        sha256: "d4f6a25ef32fa1fa4734146981994ee760232cb077c80fea6487d78a077c7f27",
    },
    RobotFileEntry {
        rel_path: "assets/link6_4.obj",
        sha256: "be353480fe71d46f7a96f0a3cbb7e112caaf8d88368826f321a36a253c8749b2",
    },
    RobotFileEntry {
        rel_path: "assets/link6_5.obj",
        sha256: "7c87664623c3e1a6cb330db273227a69626dc5e53b4caff1d4ee7911eb3340c6",
    },
    RobotFileEntry {
        rel_path: "assets/link6_6.obj",
        sha256: "8fbc031e0d07b795ebf99115c75223141caaba317cab569159f3d477a7821681",
    },
    RobotFileEntry {
        rel_path: "assets/link6_7.obj",
        sha256: "7dc5ebb799fe281aab27d6e84e7a4efa0a8e42da2369ec83de3ea3f206f62d73",
    },
    RobotFileEntry {
        rel_path: "assets/link6_8.obj",
        sha256: "e3f77381817a341030f9dcc4c4aa7c559f80411b453fd87eb0fefecca82151bf",
    },
    RobotFileEntry {
        rel_path: "assets/link6_9.obj",
        sha256: "25a56ea9b02a03b6cb5a81f31c54f54d0185e1a0b3937c37e4289d896e50215a",
    },
    RobotFileEntry {
        rel_path: "assets/link7.stl",
        sha256: "92ac6afcf7574c034d3170d8a68e95ac9048ab9d0dd5bbd8311b86e551b9ab1c",
    },
    RobotFileEntry {
        rel_path: "assets/link7_0.obj",
        sha256: "04586b0bde011715cfc22072ac72fe0717eb4d4817bcf665987ce6cd88eb2b93",
    },
    RobotFileEntry {
        rel_path: "assets/link7_1.obj",
        sha256: "c3f72289f394c9d6749a4a327fb11f05b203c37c95032c92f28019b40ebe7e00",
    },
    RobotFileEntry {
        rel_path: "assets/link7_2.obj",
        sha256: "d2faecedb304d0989040d082410378dc949dbbda23bd18c05134f08aae984db5",
    },
    RobotFileEntry {
        rel_path: "assets/link7_3.obj",
        sha256: "b62d87c4d4bdb7b281ed341d347c39dad0e50bf36aed8ac11d050073701d5f70",
    },
    RobotFileEntry {
        rel_path: "assets/link7_4.obj",
        sha256: "cb78ccb61fd4ad6c7bff4c4d2e6cb41e1964a5a3e1a28e67c0c6202371cfc018",
    },
    RobotFileEntry {
        rel_path: "assets/link7_5.obj",
        sha256: "099071d3090b51471ba52f4f90814fd3089f4975d196e4d488117073d0bfe491",
    },
    RobotFileEntry {
        rel_path: "assets/link7_6.obj",
        sha256: "99469e2d95ab74ce0292f2f16954c87a8a7dc16652e62e970fe37c94330a81bb",
    },
    RobotFileEntry {
        rel_path: "assets/link7_7.obj",
        sha256: "426c3db8a19373f3dc73d4bec672e948121b2914c10e2e7b9c7ea80643a19e54",
    },
    RobotFileEntry {
        rel_path: "hand.xml",
        sha256: "d2a6539d0fd7c55c75c14f11c78f04505ee33f31d93e6112e3ad7120e5ee786a",
    },
    RobotFileEntry {
        rel_path: "mjx_hand.xml",
        sha256: "cf1d16467d4bd5c69f77cdcc5af2e7e1ad957416661f20d3c4029b73622b4068",
    },
    RobotFileEntry {
        rel_path: "mjx_panda.xml",
        sha256: "0584e8f5e30a6b33125a9aeb6f03756490ad9fa0883563d1a24e6b8647662843",
    },
    RobotFileEntry {
        rel_path: "mjx_panda_nohand.xml",
        sha256: "744cdcbd5ecb9ea944247e5f3e2630cbca00765643f03c27fec8acfbf461cc10",
    },
    RobotFileEntry {
        rel_path: "mjx_scene.xml",
        sha256: "f44dbff11270469ba74bef5ee4349d8e483f85d1c0c1e7883fc84aabb73be3f5",
    },
    RobotFileEntry {
        rel_path: "mjx_single_cube.xml",
        sha256: "333997ddcb065ff94871247fb2b96e1847119549bfba7a6db645fdb6cdc5199b",
    },
    RobotFileEntry {
        rel_path: "panda.xml",
        sha256: "c047a49f3c770ff2393e2a74f7e0fbd9d99080a305407254f8ff53ac053cde3b",
    },
    RobotFileEntry {
        rel_path: "panda_nohand.xml",
        sha256: "f05c9674dbc6081c8f096133d8537bdd977f87ec8eeb6264a77a9295ae88af09",
    },
    RobotFileEntry {
        rel_path: "scene.xml",
        sha256: "d3933265c01e4301f192163364b2389013c283a9b1645ab158da8a5d837789a7",
    },
];

pub const MANIFEST_UNIVERSAL_ROBOTS_UR5E: &[RobotFileEntry] = &[
    RobotFileEntry {
        rel_path: "CHANGELOG.md",
        sha256: "fdd7bcb68ef1462eea538b540926316da254524246a7e24d862315efeca314e7",
    },
    RobotFileEntry {
        rel_path: "LICENSE",
        sha256: "5ec71ccf66c8d03261448f2441a586765b97f2248c860a1ae19689fb1c45cee6",
    },
    RobotFileEntry {
        rel_path: "README.md",
        sha256: "435600d4f00cfdbd7edec4b60f0cd7fbb539f39abaefcd8bb3994beed3b1156a",
    },
    RobotFileEntry {
        rel_path: "assets/base_0.obj",
        sha256: "9a3b21f1524baef6af8a52d7af90b6e94b79f7e3c2b04a0f6581f74d22291b0b",
    },
    RobotFileEntry {
        rel_path: "assets/base_1.obj",
        sha256: "cf7d54691a2c1eeda280955ebd6bd83c2dbecfc46fb53c10198f05d107511b50",
    },
    RobotFileEntry {
        rel_path: "assets/forearm_0.obj",
        sha256: "64c049a55149c2ab355594d52302b53d3e34da3677ceaa1917c427cde7743146",
    },
    RobotFileEntry {
        rel_path: "assets/forearm_1.obj",
        sha256: "a96fe203015cf532b193f414cd01268c7c36795e51a837dd33afd122334f81f2",
    },
    RobotFileEntry {
        rel_path: "assets/forearm_2.obj",
        sha256: "05b436505fc595aeab26675590c2b56b88a65b2d52d6352096fed9f07cb4c4ca",
    },
    RobotFileEntry {
        rel_path: "assets/forearm_3.obj",
        sha256: "fa31af19cfad7a765b62e8a2d5931cb014b88de84195a7850b4e5ee902112e9a",
    },
    RobotFileEntry {
        rel_path: "assets/shoulder_0.obj",
        sha256: "477387a7e7312782a6040484a3c2c2fcee33f40109f419076e31b6f6e1692c68",
    },
    RobotFileEntry {
        rel_path: "assets/shoulder_1.obj",
        sha256: "8537bba02804640ddf6e260f79fe66e895b3229ed3d44298a95e8e027eb5d435",
    },
    RobotFileEntry {
        rel_path: "assets/shoulder_2.obj",
        sha256: "291714518416bb8f0bafbf123867db011ecbf5146a05245ca5893ee8c57d4e21",
    },
    RobotFileEntry {
        rel_path: "assets/upperarm_0.obj",
        sha256: "14143d4f1175a7dbacc8e2f2f98f1cac5a2b2e238cd46cd03654d31f2610eb53",
    },
    RobotFileEntry {
        rel_path: "assets/upperarm_1.obj",
        sha256: "272899e927f4a32b7c25e34560ec70654c0346cc8ed1c616c0555f3f53b32d14",
    },
    RobotFileEntry {
        rel_path: "assets/upperarm_2.obj",
        sha256: "86c05350d60eb0e7e28a81b544267478b7db997baba41cef19088ebbeffecfa1",
    },
    RobotFileEntry {
        rel_path: "assets/upperarm_3.obj",
        sha256: "b257dab441e6fab64ea03b4b87029d8a96554ad1a513cce944d56acba0ad948a",
    },
    RobotFileEntry {
        rel_path: "assets/wrist1_0.obj",
        sha256: "7ef0c59b5c5d56a9902435c9a058b27d2a38c85fe2bae02d00a9284dd1f4d519",
    },
    RobotFileEntry {
        rel_path: "assets/wrist1_1.obj",
        sha256: "ee6d5c562e6becef94109b0543329080d285d1aef521a01ed98e18a5bf1e8684",
    },
    RobotFileEntry {
        rel_path: "assets/wrist1_2.obj",
        sha256: "88c66dc64f15391287147d50add37729a3f41dadd80b1f859cf2cb6d45daf32a",
    },
    RobotFileEntry {
        rel_path: "assets/wrist2_0.obj",
        sha256: "2ac2e2e39d8f7005bc3b3ab26cd61634be2e14930074615da5318b9ee7c569a8",
    },
    RobotFileEntry {
        rel_path: "assets/wrist2_1.obj",
        sha256: "a721d06dc61d3b3a8ec58c035c9e3358ed30d6991a72e077d8abf3c3c203b633",
    },
    RobotFileEntry {
        rel_path: "assets/wrist2_2.obj",
        sha256: "6df4335c8bd5e881fda2c224f770115ffe9ddd0cd321ebe3c0a4a310796f0987",
    },
    RobotFileEntry {
        rel_path: "assets/wrist3.obj",
        sha256: "0e51748f9c93bd66604360a5cf7e2e8a6e754550be64076333ff4fc19ec90c61",
    },
    RobotFileEntry {
        rel_path: "scene.xml",
        sha256: "139e7214aa90da401fa8fb4c78f46e1c57f9b1ad849780d5a379da9d047fc339",
    },
    RobotFileEntry {
        rel_path: "ur5e.xml",
        sha256: "2311486b7d013caa5db76d0abe46b5b235642c7baf3b91fbb7dbd93048774fa5",
    },
];

pub const MANIFEST_ROBOTSTUDIO_SO101: &[RobotFileEntry] = &[
    RobotFileEntry {
        rel_path: "CHANGELOG.md",
        sha256: "ac7f6205e40f0fb2bc08ff3ff4c5e5092dacf8d78cb03f024ae9aae33738acc4",
    },
    RobotFileEntry {
        rel_path: "LICENSE",
        sha256: "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
    },
    RobotFileEntry {
        rel_path: "README.md",
        sha256: "e2344e7c14290bed85c7907247aecb8bf6cb4392e3de0d7c45680efe9bb9b5a9",
    },
    RobotFileEntry {
        rel_path: "assets/base_motor_holder_so101_v1.stl",
        sha256: "8cd2f241037ea377af1191fffe0dd9d9006beea6dcc48543660ed41647072424",
    },
    RobotFileEntry {
        rel_path: "assets/base_so101_v2.stl",
        sha256: "bb12b7026575e1f70ccc7240051f9d943553bf34e5128537de6cd86fae33924d",
    },
    RobotFileEntry {
        rel_path: "assets/motor_holder_so101_base_v1.stl",
        sha256: "31242ae6fb59d8b15c66617b88ad8e9bded62d57c35d11c0c43a70d2f4caa95b",
    },
    RobotFileEntry {
        rel_path: "assets/motor_holder_so101_wrist_v1.stl",
        sha256: "887f92e6013cb64ea3a1ab8675e92da1e0beacfd5e001f972523540545e08011",
    },
    RobotFileEntry {
        rel_path: "assets/moving_jaw_so101_gripper_part0_v1.stl",
        sha256: "3a92e115d1934d4c45cff808c4eff2ea10361a137a7f89940033a1f8a821b88c",
    },
    RobotFileEntry {
        rel_path: "assets/moving_jaw_so101_gripper_part1_v1.stl",
        sha256: "d10f6c671d26f62988ec95efee9370a0657b5833b3c5f8aad59fd69a87ef2aee",
    },
    RobotFileEntry {
        rel_path: "assets/moving_jaw_so101_gripper_v1.stl",
        sha256: "e8a5dc040b98e27453a5b74f9087d1dbca14589cf9a17c4de7868d5ab98413cd",
    },
    RobotFileEntry {
        rel_path: "assets/moving_jaw_so101_v1.stl",
        sha256: "785a9dded2f474bc1d869e0d3dae398a3dcd9c0c345640040472210d2861fa9d",
    },
    RobotFileEntry {
        rel_path: "assets/rotation_pitch_so101_v1.stl",
        sha256: "9be900cc2a2bf718102841ef82ef8d2873842427648092c8ed2ca1e2ef4ffa34",
    },
    RobotFileEntry {
        rel_path: "assets/sts3215_03a_no_horn_v1.stl",
        sha256: "75ef3781b752e4065891aea855e34dc161a38a549549cd0970cedd07eae6f887",
    },
    RobotFileEntry {
        rel_path: "assets/sts3215_03a_v1.stl",
        sha256: "a37c871fb502483ab96c256baf457d36f2e97afc9205313d9c5ab275ef941cd0",
    },
    RobotFileEntry {
        rel_path: "assets/under_arm_so101_v1.stl",
        sha256: "d01d1f2de365651dcad9d6669e94ff87ff7652b5bb2d10752a66a456a86dbc71",
    },
    RobotFileEntry {
        rel_path: "assets/upper_arm_so101_v1.stl",
        sha256: "475056e03a17e71919b82fd88ab9a0b898ab50164f2a7943652a6b2941bb2d4f",
    },
    RobotFileEntry {
        rel_path: "assets/waveshare_mounting_plate_so101_v2.stl",
        sha256: "e197e24005a07d01bbc06a8c42311664eaeda415bf859f68fa247884d0f1a6e9",
    },
    RobotFileEntry {
        rel_path: "assets/wrist_roll_follower_so101_camera_mount.stl",
        sha256: "58c457b33a26d9c9bb337aa351173e7123f84719a93f486541adef6eba57ae21",
    },
    RobotFileEntry {
        rel_path: "assets/wrist_roll_follower_so101_gripper_part0_v1.stl",
        sha256: "370eb470a6ab48b08febcaeb5274d2bcc91246692532ce12c795fb82977def72",
    },
    RobotFileEntry {
        rel_path: "assets/wrist_roll_follower_so101_gripper_v1.stl",
        sha256: "65f32debcf265420c0160afe004f8befc5df4b3e578fd59ebaa62eade0371224",
    },
    RobotFileEntry {
        rel_path: "assets/wrist_roll_follower_so101_v1.stl",
        sha256: "4b17b410a12d64ec39554abc3e8054d8a97384b2dc4a8d95a5ecb2a93670f5f4",
    },
    RobotFileEntry {
        rel_path: "assets/wrist_roll_pitch_so101_v2.stl",
        sha256: "6c7ec5525b4d8b9e397a30ab4bb0037156a5d5f38a4adf2c7d943d6c56eda5ae",
    },
    RobotFileEntry {
        rel_path: "scene.xml",
        sha256: "d3037f0fd36b61a9b6805b2c79831e7a392276d0f490145d01f718542eee9150",
    },
    RobotFileEntry {
        rel_path: "scene_box.xml",
        sha256: "14c3826f23889587e63b88ef9a0e7d72318ffe13078fad8287c56dbdb9ba9ad8",
    },
    RobotFileEntry {
        rel_path: "so101.xml",
        sha256: "982c02c027ec0c62d3459d0a6eb00dfb7dc13a451992e72ce99addc71f209805",
    },
];

pub const MANIFEST_TRS_SO_ARM100: &[RobotFileEntry] = &[
    RobotFileEntry {
        rel_path: "CHANGELOG.md",
        sha256: "e90ec342551262d86d8aa2b3a6ff57571c6a5ddcbaaee970b367ceb0c12c1c83",
    },
    RobotFileEntry {
        rel_path: "LICENSE",
        sha256: "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4",
    },
    RobotFileEntry {
        rel_path: "README.md",
        sha256: "f1b528b98d3727b0f7533ff3d1d5508dbdfa94b6137299a598a0561fcb80c3cf",
    },
    RobotFileEntry {
        rel_path: "assets/Base.stl",
        sha256: "bb8afb0303c0125f265a797625cfaf646ac214d5d2dc9c986348c415755e2a74",
    },
    RobotFileEntry {
        rel_path: "assets/Base_Motor.stl",
        sha256: "aac4485d448eca418d2a93df3f78f449bd59b21ec1af2a579171819fd44ea576",
    },
    RobotFileEntry {
        rel_path: "assets/Fixed_Jaw.stl",
        sha256: "5528867073033eaa4c27a8087180954f3f0635bd69d517d5cace92f01dd266b2",
    },
    RobotFileEntry {
        rel_path: "assets/Fixed_Jaw_Collision_1.stl",
        sha256: "c6f83e6b45d9bd3e3af5f624bd514604230609ff9a941702ab890cf366c684dd",
    },
    RobotFileEntry {
        rel_path: "assets/Fixed_Jaw_Collision_2.stl",
        sha256: "4b142e4390f13b15982612e705fa8e593a84c735ed4744aa72e555c06144a740",
    },
    RobotFileEntry {
        rel_path: "assets/Fixed_Jaw_Motor.stl",
        sha256: "0321bfb902d5a119c4f2a934ab4be7e9ea8c93a02e1685f066f99c24a5ca3ecf",
    },
    RobotFileEntry {
        rel_path: "assets/Lower_Arm.stl",
        sha256: "a04511bc65cbb702b2d6023764de947888b06a09fbf272803f39c22724329a3e",
    },
    RobotFileEntry {
        rel_path: "assets/Lower_Arm_Motor.stl",
        sha256: "07368fa4c50dea70e8157accee71072120c0cb374f672c85aba1d081702bc476",
    },
    RobotFileEntry {
        rel_path: "assets/Moving_Jaw.stl",
        sha256: "6d9c923024c75e6f0a8d8300317c4d8a17dd49880260cbc60b7fe5e0c6dadfa8",
    },
    RobotFileEntry {
        rel_path: "assets/Moving_Jaw_Collision_1.stl",
        sha256: "2221d6aab391dda19dd6a65e20d6a6fab3614e375e4b663ec48bc6e71f5bd258",
    },
    RobotFileEntry {
        rel_path: "assets/Moving_Jaw_Collision_2.stl",
        sha256: "090684040392589bdb07436debf17da0af8998c7b954c252fecf7a59515da020",
    },
    RobotFileEntry {
        rel_path: "assets/Moving_Jaw_Collision_3.stl",
        sha256: "f7fd477de449365ba659425a01ac8c3c0f299b8609a6b832968b7fdb616d3746",
    },
    RobotFileEntry {
        rel_path: "assets/Rotation_Pitch.stl",
        sha256: "4a1476f57d28d2c065bc0ede6a674cb3ebacf1193372916ef1e0ff32eeb92cf0",
    },
    RobotFileEntry {
        rel_path: "assets/Rotation_Pitch_Motor.stl",
        sha256: "f4fbcf18d8f2e91d12a767c1679430140dce0c81ea1478cc153bfce3a162db61",
    },
    RobotFileEntry {
        rel_path: "assets/Upper_Arm.stl",
        sha256: "d97ad37c90400fe39bb2d5ace8b4290f3d1262e13f1d4f166494421752d5f3b7",
    },
    RobotFileEntry {
        rel_path: "assets/Upper_Arm_Motor.stl",
        sha256: "bafdb2cb9e9a884e62b5fbf15b1f706a65771da82764dbe703df128d9f34d723",
    },
    RobotFileEntry {
        rel_path: "assets/Wrist_Pitch_Roll.stl",
        sha256: "58e83ce1c8b24e1fa3a79672ea965ea4143986c81a21386dcd6da1cbcfdc94bb",
    },
    RobotFileEntry {
        rel_path: "assets/Wrist_Pitch_Roll_Motor.stl",
        sha256: "89ac3fb1d2536fa4f7c40e7449be4b934d7d776f9cd0453c842767f980ff6c18",
    },
    RobotFileEntry {
        rel_path: "scene.xml",
        sha256: "d4c7e337b9b5efb9ff081300f4af48ed23c5acacccdaaa95d5a295b6ac5238f8",
    },
    RobotFileEntry {
        rel_path: "so_arm100.xml",
        sha256: "1901fe7e86d2458e2011390bf52014c1f6f4fcea79abef1788b3108ea9781955",
    },
];

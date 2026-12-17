// swift-tools-version: 6.1
import PackageDescription

let package = Package(
  name: "SwiftLabKawaiiPhysics",
  platforms: [
    .macOS(.v15),
    .visionOS(.v1),
    .iOS(.v18),
    .tvOS(.v18),
  ],
  products: [
    .library(
      name: "LabKawaiiPhysics",
      type: .dynamic,
      targets: [
        "LabKawaiiPhysics",
      ]
    ),
  ],
  targets: [
    .target(
      name: "KawaiiPhysics",
      path: ".",
      sources: [
        "LabKawaiiPhysics/src/KawaiiPhysics/Library",
        "Sources/KawaiiPhysics",
      ],
      publicHeadersPath: "include",
      cxxSettings: [
        .headerSearchPath("LabKawaiiPhysics/include"),
      ],
      linkerSettings: [
        .linkedLibrary("pthread", .when(platforms: [.linux])),
      ]
    ),

    .target(
      name: "LabKawaiiPhysics",
      dependencies: [
        .target(name: "KawaiiPhysics"),
      ],
      swiftSettings: [
        .interoperabilityMode(.Cxx),
      ]
    ),

    .testTarget(
      name: "LabKawaiiPhysicsTests",
      dependencies: [
        .target(name: "LabKawaiiPhysics"),
      ],
      swiftSettings: [
        .interoperabilityMode(.Cxx),
      ]
    ),
  ],
  cxxLanguageStandard: .cxx20
)

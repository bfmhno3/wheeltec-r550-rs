{
  description = "Rust firmware for the WHEELTEC R550 omni robot (C30D board)";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs =
    { nixpkgs, rust-overlay, ... }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forEachSystem =
        f:
        nixpkgs.lib.genAttrs systems (
          system:
          f (
            import nixpkgs {
              inherit system;
              overlays = [ rust-overlay.overlays.default ];
            }
          )
        );
    in
    {
      devShells = forEachSystem (pkgs: {
        default = pkgs.mkShell {
          packages = [
            (pkgs.rust-bin.fromRustupToolchainFile ./rust-toolchain.toml)
            pkgs.cargo-deny
            pkgs.cargo-edit
            pkgs.cocogitto
            pkgs.flip-link
            pkgs.just
            pkgs.nixfmt
            pkgs.probe-rs-tools
            pkgs.rerun
            pkgs.taplo
            pkgs.treefmt
            pkgs.typos
          ];
        };
        cad = pkgs.mkShell {
          packages = [ pkgs.freecad ];
        };
      });
    };
}

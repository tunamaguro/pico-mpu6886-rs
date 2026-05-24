{
  description = "RP2040 rust project";
  
  inputs = {
    nixpkgs.url = "github:nixos/nixpkgs?ref=nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
  };

  outputs = { nixpkgs, flake-utils, rust-overlay, ... }:
    flake-utils.lib.eachDefaultSystem(
      system:
      let 
        overlays = [ (import rust-overlay) ];
        pkgs = import nixpkgs {
          inherit system overlays;
        };

        rustToolChain = pkgs.rust-bin.stable.latest.default.override {
          targets = [ "thumbv6m-none-eabi" ];
          extensions = [
            "rust-src"
            "rust-analyzer"
          ];
        };
      in 
      {
        devShells.default = pkgs.mkShell {
          packages = [
            rustToolChain
            pkgs.flip-link
            pkgs.probe-rs-tools
            pkgs.elf2uf2-rs
          ];
        };
      }
    );
}

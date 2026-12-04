import Foundation

/// The menu-bar app's Uninstall item: runs the bundled `uninstall.sh` (the script the release zip
/// ships, `tools/dist/uninstall.sh`) in Terminal, where `sudo` can ask for the password it needs
/// to remove the audio driver from `/Library/Audio/Plug-Ins/HAL`.
public enum Uninstaller {
    public static let scriptName = "uninstall.sh"
    public static let commandName = "Uninstall Wing Simulator.command"

    /// The bundled script (`Contents/Resources/uninstall.sh`), else the checkout's copy from the
    /// bundle's `WingSimRepoRoot` key (dev builds run without build.sh).
    public static func findScript(bundle: Bundle = .main) -> URL? {
        var candidates: [URL] = []
        if let r = bundle.resourceURL {
            candidates.append(r.appending(path: scriptName))
        }
        if let root = bundle.object(forInfoDictionaryKey: DaemonPaths.repoRootKey) as? String, !root.isEmpty {
            candidates.append(URL(filePath: root, directoryHint: .isDirectory)
                .appending(path: "tools/dist/\(scriptName)"))
        }
        return candidates.first { FileManager.default.isReadableFile(atPath: $0.path(percentEncoded: false)) }
    }

    /// Single-quote `s` for bash.
    public static func shellQuote(_ s: String) -> String {
        "'" + s.replacingOccurrences(of: "'", with: "'\\''") + "'"
    }

    /// The `.command` wrapper: uninstall the app in `appDir` (wherever this copy lives, not only
    /// `~/Applications`) and the driver without a second question; extra arguments pass through.
    public static func commandText(script: URL, appDir: URL, stateDir: URL) -> String {
        let q = { (u: URL) in shellQuote(u.path(percentEncoded: false)) }
        return """
        #!/bin/bash
        # Written by WingSimMenu > Uninstall…; safe to delete.
        export WINGSIM_STATE_DIR=\(q(stateDir))
        bash \(q(script)) --remove-driver --app-dir \(q(appDir)) "$@"
        rc=$?
        rm -rf "$(dirname "$0")"
        exit $rc

        """
    }

    /// Copy `script` out of the app (the script deletes the app, itself included) into a fresh
    /// folder under `tmp` and write the executable `.command` wrapper next to it. Returns the wrapper.
    public static func prepare(script: URL, appDir: URL, stateDir: URL,
                               tmp: URL = FileManager.default.temporaryDirectory) throws -> URL {
        let fm = FileManager.default
        let dir = tmp.appending(path: "wingsim-uninstall-\(UUID().uuidString)", directoryHint: .isDirectory)
        try fm.createDirectory(at: dir, withIntermediateDirectories: true)
        let copy = dir.appending(path: scriptName)
        try fm.copyItem(at: script, to: copy)
        let command = dir.appending(path: commandName)
        try Data(commandText(script: copy, appDir: appDir, stateDir: stateDir).utf8).write(to: command)
        try fm.setAttributes([.posixPermissions: 0o755], ofItemAtPath: command.path(percentEncoded: false))
        return command
    }
}

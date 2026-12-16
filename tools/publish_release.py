#!/usr/bin/env python3
"""Publish only complete, verified platform bundles, using a draft until ready."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile


class GitHub:
    def run(self, *args, allow_missing=False):
        result = subprocess.run(['gh', *args], capture_output=True, text=True)
        if result.returncode:
            if allow_missing and 'HTTP 404' in result.stderr:
                return None
            raise RuntimeError(result.stderr.strip() or result.stdout.strip())
        return json.loads(result.stdout) if args[0] == 'api' and result.stdout.strip() else result.stdout.strip()


def digest(path):
    checksum = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            checksum.update(chunk)
    return checksum.hexdigest()


def find_release(gh, api_root, tag):
    # The tag endpoint only guarantees published releases. The authenticated
    # list also includes drafts, so interrupted uploads can safely resume.
    page = 1
    while True:
        releases = gh.run('api', f'{api_root}/releases?per_page=100&page={page}')
        for release in releases:
            if release['tag_name'] == tag:
                return release
        if len(releases) < 100:
            return None
        page += 1


def package_files(directory, version):
    files = sorted(path for path in directory.iterdir() if path.is_file() and path.name != 'SHA256SUMS')
    expected = {
        'Ubuntu22.04-x86_64-standalone.deb',
        'Ubuntu24.04-x86_64-standalone.deb', 'Ubuntu24.04-x86_64-jazzy.deb',
        'Windows-AMD64-Setup.exe', 'Windows-AMD64.zip', 'Darwin-arm64.dmg',
    }
    expected = {f'lidar_studio-{version}-{name}' for name in expected}
    seen = {p.name for p in files if p.stat().st_size}
    if seen != expected or len(files) != len(expected):
        raise ValueError(f'Invalid packages for {version}. Missing or empty: {sorted(expected - seen)}. '
                         f'Unexpected: {sorted({p.name for p in files} - expected)}')
    return files


def publish(directory, repo, sha, version, tag, run_url, gh=None):
    if not re.fullmatch(r'[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+', repo):
        raise ValueError('Invalid repository')
    if not re.fullmatch(r'[0-9a-f]{40}', sha) or not re.fullmatch(r'(0|[1-9]\d*)\.(0|[1-9]\d*)\.(0|[1-9]\d*)', version) or tag != 'v' + version:
        raise ValueError('Release source, version and tag must match the CI metadata')
    files = package_files(directory, version)
    checksum_path = directory / 'SHA256SUMS'
    checksum_path.write_text(''.join(f'{digest(path)}  {path.name}\n' for path in files), encoding='ascii')
    files.append(checksum_path)
    gh = gh or GitHub()
    api_root = f'repos/{repo}'
    reference = gh.run('api', f'{api_root}/git/ref/tags/{tag}', allow_missing=True)
    if reference is None:
        gh.run('api', '--method', 'POST', f'{api_root}/git/refs', '-f', f'ref=refs/tags/{tag}', '-f', f'sha={sha}')
    else:
        commit = reference['object']['sha']
        if reference['object']['type'] == 'tag':
            commit = gh.run('api', f'{api_root}/commits/{tag}')['sha']
        if commit != sha:
            raise ValueError('Refusing to move an existing release tag to a different commit')
    release = find_release(gh, api_root, tag)
    if release and not release['draft']:
        print(f'{tag} is already published from this commit; published assets remain unchanged.')
        return release['html_url']
    notes = (
        f'Automatically built from [{sha[:7]}](https://github.com/{repo}/commit/{sha}) after all platform checks passed.\n\n'
        f'[Build and validation]({run_url})\n\n'
        '- **Direct Ethernet on Ubuntu, Windows and macOS:** receive supported LiDARs and record raw UDP packets to PCAP.\n'
        '- On **Ubuntu 22.04 or 24.04**, download the standalone `.deb` matching your Ubuntu version and install it with APT. '
        f'On 22.04, run `sudo apt install ./lidar_studio-{version}-Ubuntu22.04-x86_64-standalone.deb` in the download folder.\n'
        '- On **Ubuntu 24.04 with ROS 2 Jazzy**, use the `-jazzy.deb` for ROS 2 bags, topics and MCAP recording.\n'
        '- **Mac object detection is ready offline:** original CenterPoint tiny + AWML ShortRange weights and a private CPU Python runtime are included; no Homebrew/model setup is needed.\n'
        '- Linux/Windows learned detection and all custom training environments use the optional setup described in the README.\n'
        '- **macOS requires Apple Silicon and macOS 15 or later.** Intel Macs are not supported by the ARM64 package.\n'
        '- macOS bundles are ad-hoc signed and **not Apple-notarized**; Gatekeeper can block downloaded apps. '
        f'[First-launch instructions](https://github.com/{repo}/blob/{sha}/docs/guide.md#macos-first-launch).\n\n'
        '- On **Windows x64**, run `Windows-AMD64-Setup.exe` and open **LiDAR Studio** from Start. '
        'For the portable build, extract the ZIP and run `lidar_studio.exe`. '
        'On **macOS**, open the DMG and copy the app to Applications.\n\n'
        'You can verify each download with `SHA256SUMS`.\n'
    )
    if release is None:
        with tempfile.TemporaryDirectory(prefix='lidar-release-') as temporary:
            request_path = Path(temporary) / 'release.json'
            request_path.write_text(json.dumps({'tag_name': tag, 'target_commitish': sha, 'draft': True,
                                               'name': f'LiDAR Studio {tag}', 'body': notes}), encoding='utf-8')
            release = gh.run('api', '--method', 'POST', f'{api_root}/releases', '--input', str(request_path))
    gh.run('release', 'upload', tag, '--repo', repo, *map(str, files), '--clobber')
    uploaded = gh.run('api', f'{api_root}/releases/{release["id"]}')
    assets = {asset['name']: asset for asset in uploaded['assets']}
    if assets.keys() != {path.name for path in files}:
        raise RuntimeError('Release remains a draft: uploaded assets differ from the expected set')
    for path in files:
        asset = assets.get(path.name)
        if not asset or asset['size'] != path.stat().st_size:
            raise RuntimeError(f'Release remains a draft: incomplete upload for {path.name}')
        if asset.get('digest') and asset['digest'] != 'sha256:' + digest(path):
            raise RuntimeError(f'Release remains a draft: checksum mismatch for {path.name}')
    gh.run('release', 'edit', tag, '--repo', repo, '--draft=false', '--latest')
    return uploaded['html_url']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--assets', type=Path, required=True)
    args = parser.parse_args()
    repo = os.environ['GITHUB_REPOSITORY']
    url = publish(args.assets.resolve(), repo, os.environ['GITHUB_SHA'], os.environ['RELEASE_VERSION'],
                  os.environ['RELEASE_TAG'], f'https://github.com/{repo}/actions/runs/{os.environ["GITHUB_RUN_ID"]}')
    print('Release:', url)


if __name__ == '__main__':
    main()

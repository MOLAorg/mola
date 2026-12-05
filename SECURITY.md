# Security Policy

## Supported versions

Security fixes are made on the `develop` branch and shipped in the next MOLA
release.

## Reporting a vulnerability

Please **do not open a public issue** for a security problem.

Report it privately through GitHub instead: open the
[Security tab](https://github.com/MOLAorg/mola/security) of this repository and
click **"Report a vulnerability"**. If you cannot use GitHub, write to the
maintainer address listed in any `package.xml` of this repository.

Please include, if possible:

- the affected version or commit,
- the affected package, class or tool,
- a description of the problem and its impact,
- steps or a sample input file to reproduce it.

We will acknowledge the report, work on a fix in a private security advisory,
and coordinate the release and any public disclosure with you. Reporters are
credited in the advisory unless they prefer otherwise.

## Scope

MOLA reads files and messages that may come from untrusted sources: metric map
files (`.mm`), rawlogs, rosbags and other datasets, configuration files, and
requests to its ROS 2 services (e.g. map loading). Memory-safety bugs
(out-of-bounds reads or writes, unbounded allocations, crashes) triggered by
malformed input of this kind are in scope.

Issues in MRPT itself should be reported to
[MRPT](https://github.com/MRPT/mrpt/security).

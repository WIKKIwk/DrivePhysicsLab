# Security policy

The current development line is the focus of security fixes. The historical `v0.1.0` tag has no separate backport commitment.

Use **Security → Advisories → Report a vulnerability** if the repository offers private vulnerability reporting. Otherwise, use the public contact method displayed on the [repository owner's GitHub profile](https://github.com/WIKKIwk) to send a private message. Keep vulnerability details out of public issues while the maintainer investigates.

Include the version or commit, affected entry point, prerequisites, impact, and the smallest safe reproduction. For input-processing issues, provide a description or a minimized fixture that can be handled safely. Remove secrets, credentials and unrelated personal data.

The browser laboratory loads local GLBs in the browser. The Node scenario CLI reads and writes local files. Scenario size and execution guards cover common accidental resource exhaustion. Deployments that accept untrusted input need process isolation and CPU, memory and wall-time limits.

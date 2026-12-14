# Security

Report issues against the latest release or main. Use GitHub **Security → Report a vulnerability** if enabled. If unavailable, request a private reporting channel from a maintainer without posting details publicly. Do not publish exploits, secrets or private models.

Include the revision, OS, backend, expected behavior, impact and a minimal sanitized reproducer in the private report.

Treat imported assets as untrusted. Run MCP with a dedicated working directory and least privilege. Tool profiles control discovery, not access. Keep live stdio local. Do not expose it as an unauthenticated network service.

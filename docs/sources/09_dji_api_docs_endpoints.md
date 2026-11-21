# DJI API - Docs, Endpoints & OpenAPI | APIs.io

> **Nguồn gốc / URL:** https://apis.io/providers/dji/

---

## DJI

DJI (Da-Jiang Innovations) is the world's leading manufacturer of civilian drones, aerial-imaging systems, gimbals, and robotics platforms. Its developer program at developer.dji.com exposes several products for building on DJI hardware: the Cloud API (device management, media, and live streaming for enterprise fleets), the FlightHub 2 API, the Mobile SDK (Android/iOS), the Payload SDK for building custom payloads, the Onboard SDK, the Edge SDK, the Windows SDK, the UX SDK, and the Guidance and RoboMaster SDKs. Developers register an application through a DJI developer account to obtain an App Key, App Secret, and App License that activate SDK and Cloud API access.

DJI is profiled on theAPIs.ionetwork. Tagged areas include Company, Drones, UAV, Aerial Imaging, and Robotics.

DJI’s developer surface includes engineering blog, documentation, API reference, support, authentication, changelog, and 18 more developer resources.

### Kin Score

```text
<a href="https://apis.io/providers/dji/"><img src="https://apis.io/badge/dji/card.svg" alt="DJI on APIs.io — Kin Score by API Evangelist"></a>
```

- Machine-Readable Contract+18 pts— api_specs includes an OpenAPI documentAsk about this →
- MCP Server+12 pts— deployment.mode + probe verdict on the mcp/ manifest, not the pointer; an unprobed slug falls back to authorshipAsk about this →
- Agentic Access Contract+10 pts— agentic_access artifact present (x-agentic-access), graded by authorAsk about this →
- Idempotency+9 pts— OpenAPI mutating operations declare an idempotency key — a header, a request-body property, or a named de-duplication token whose own description says so (verified); else common[].type matches /idempoten/i (documented)Ask about this →
- Stable Error Semantics+8 pts— OpenAPI $refs a shared error schema across 4xx/5xx responses (verified), else common[].type includes ErrorCatalog / ErrorCodes / DeclineCodesAsk about this →
- A2A Agent Card+8 pts— a2a/-a2a.yml manifest, graded on conformance.grade against A2A 1.0.0Ask about this →

- Contract Qualityscores 0.0 — up to +25.0 composite pointsAsk about this →
- Contract Governancescores 0.0 — up to +12.0 composite pointsAsk about this →
- Access Clarityscores 42.6 — up to +11.5 composite pointsAsk about this →

### Markets this provider is inprovisional

TheKin Score Market layerreads a provider inside its market:
  its position, and how deep its integrations go. Depth is only comparable within a position. Provisional and unweighted:
  not part of the Kin Score or agent readiness.

Registered MCP server and declares compatibility arereport only — not weighted.
  Undeclared means we found nothing we can read, so there is no number: we never infer integrations.

### Terms of Service1

What its API terms permit and prohibit, quoted from its own page.

##### DJI

12 quoted statements, read from DJI's own page on 2026-11-09.

### Privacy & Data1

Its role, the data it processes, retention and transfers, quoted from its own privacy page.

##### DJI

24 quoted statements, read from DJI's own page on 2026-11-09.

### Eligibility1

Who may sign up and where, quoted from its own terms.

##### DJI

4 quoted statements, read from DJI's own page on 2026-11-09.

### AI Preferences1

Its stance on AI training, inference and agents, quoted from its own pages.

##### DJI

1 quoted statement, read from DJI's own page on 2026-11-09.

### Data License1

How its data and outputs may be reused, quoted from its own terms.

##### DJI

1 quoted statement, read from DJI's own page on 2026-11-09.

### Security Posture2

Authentication, domain security, vulnerability disclosure, and trust-center signals.

##### DJI Authentication

app-credentials · 1 scheme

##### DJI Domain Security

TLSv1.3 · HSTS · DMARC

### Resources

#### Get Started2

Portal, sign-up, and the first successful call

#### Documentation3

Reference material describing how the API behaves

#### Agent Surfaces1

MCP servers, agent skills, and machine-readable catalogs

#### Design & Contract1

Pagination, idempotency, versioning, errors, and events

#### Build3

SDKs, sample code, and the tooling you integrate with

#### Access & Security2

Authentication, authorization, and security posture

#### Operate3

Status, limits, changes, and where to get help

#### Commercial4

Pricing, plans, and the legal terms of use

#### Company3

The organization behind the API

#### Other2

Properties that don't map to a standard resource type

#### Source (apis.yml)

```text
aid: dji
name: DJI
description: 'DJI (Da-Jiang Innovations) is the world''s leading manufacturer of civilian drones, aerial-imaging systems,
  gimbals, and robotics platforms. Its developer program at developer.dji.com exposes several products for building on DJI
  hardware: the Cloud API (device management, media, and live streaming for enterprise fleets), the FlightHub 2 API, the Mobile
  SDK (Android/iOS), the Payload SDK for building custom payloads, the Onboard SDK, the Edge SDK, the Windows SDK, the UX
  SDK, and the Guidance and RoboMaster SDKs. Developers register an application through a DJI developer account to obtain
  an App Key, App Secret, and App License that activate SDK and Cloud API access.'
url: https://raw.githubusercontent.com/api-evangelist/dji/refs/heads/main/apis.yml
deliveryModel:
  model: saas
  open_source: false
  commercial: true
  callable_host: false
  label: Hosted service · you call their endpoint
  confidence: medium
  source:
  - pricing
  generated: '2026-08-28'
  method: derived
accessModel:
  pricing: unknown
  onboarding: unknown
  trial: false
  try_now: false
  public: false
  label: Unknown
  confidence: low
  source:
  - authentication
  - security
  generated: '2026-11-13'
  method: derived
image: https://www-cdn.djiits.com/dps/de46652dd99c67d4f8d17607e3bf0dce.jpg
x-type: company
x-source: vc-portfolio
x-backed-by:
- accel
x-tier: stub
x-tier-reason: portfolio-lead
specificationVersion: '0.23'
created: '2026-07-17'
modified: '2026-10-06'
tags:
- Company
- Drones
- UAV
- Aerial Imaging
- Robotics
- SDK
- Geospatial
- Hardware
- Enterprise
- Developer Platform
tags_raw:
- Company
- Drones
- UAV
- Aerial Imaging
- Robotics
- SDK
- Cloud API
- Geospatial
- Hardware
- Enterprise
- Developer Platform
apis: []
maintainers:
- FN: Kin Lane
  email: kin@apievangelist.com
- FN: APIs.json
  email: info@apis.io
common:
- url: https://viewpoints.dji.com/blog
  type: Blog
- url: https://viewpoints.dji.com/blog/rss.xml
  type: BlogRSS
- type: Website
  url: http://www.dji.com/
- type: DeveloperPortal
  url: https://developer.dji.com/
- type: Documentation
  url: https://developer.dji.com/cloud-api
- type: APIReference
  url: https://developer.dji.com/doc/cloud-api-tutorial/en/
- type: GitHubOrganization
  url: https://github.com/dji-sdk
- type: Support
  url: https://sdk-forum.dji.net/hc/en-us
- type: HelpCenter
  url: https://djisdksupport.zendesk.com/hc/en-us
- type: Login
  url: https://account.dji.com/
- type: TermsOfService
  url: https://developer.dji.com/policies/terms
- type: PrivacyPolicy
  url: https://www.dji.com/policy
- type: Packages
  url: packages/dji-packages.yml
- type: SDKs
  url: packages/dji-packages.yml
- type: Authentication
  url: authentication/dji-authentication.yml
- type: Lifecycle
  url: lifecycle/dji-lifecycle.yml
- type: ChangeLog
  url: changelog/dji-changelog.yml
- type: LLMsTxt
  url: llms/dji-llms.txt
- type: DomainSecurity
  url: security/dji-domain-security.yml
- type: UsageTerms
  url: terms/dji-terms-of-service.yml
- type: DataProcessing
  url: privacy/dji-privacy-policy.yml
- type: Eligibility
  url: eligibility/dji-eligibility.yml
- type: AIPreferences
  url: ai-preferences/dji-ai-preferences.yml
- type: DataLicense
  url: data-license/dji-data-license.yml
x-enrichment:
  date: '2026-07-19'
  status: backfilled
  pass: local-v1
  note: backfilled from .gitignore signal + verified work evidence
```

### DJI API — frequently asked questions

#### How do I authenticate with the DJI API?

DJI uses bearer-token authentication (app-credentials · 1 scheme). The details are profiled on APIs.io as DJI Authentication.

#### Is the DJI API ready for AI agents?

DJI has a Kin Score of 26.8 out of 100 (thin) and an Agent Readiness score of 2.5 (human-only), scored by API Evangelist on 2026-11-13.

### Work with this as data

Every provider here is available over the APIs.io API and to AI agents over MCP.

##### MCP server

One button, every client — Claude, Cursor, VS Code and the rest.

https://apis.io/mcp

##### Tools for providers

- find_providersBrowse and filter every provider in the catalog.
- get_provider_artifactsEvery artifact this provider publishes, grouped by type.
- get_provider_operationsEvery operation across all of their OpenAPIs — one call instead of parsing every spec.
- get_provider_toolsEvery MCP tool they ship, with the operation each wraps.
- get_provider_evidenceHow each part of their score was established. Free — the basis for a claim should not sit behind it.
- get_provider_ratingPRO — composite, band, trend and facet scores.
- apis_io_searchSTART HERE — APIs, providers and tags for one query, each with its total.
- resolveTurn a domain, URL or GitHub org into the provider it belongs to.
- find_cohortsEvery scored population of providers in the catalog.

##### Call it yourself

```text
curl "https://apis.io/api/v1/providers/dji"
```

```text
curl "https://apis.io/api/v1/providers?limit=25"
```

```text
curl "https://apis.io/api/v1/providers/dji/operations?limit=25"
```

```text
curl "https://apis.io/api/v1/providers/dji/evidence"
```

Calls withoutX-API-Keyneed no key. Calls with it need a paid plan —get a key.

##### Get an API key

Free tier, no form to fill in. Signing in shares your email address with us — we
      store it to create your key and to recognise you if you sign in with another
      provider. See ourPrivacy PolicyandTerms.

A second provider on the same verified email joins the account you already have.

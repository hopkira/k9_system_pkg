"""Offline tests for RSS/Atom/arXiv news parsing."""

import sys
import unittest
import urllib.parse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from k9_system_pkg.news_feed import (  # noqa: E402
    build_arxiv_query_url,
    normalize_arxiv_categories,
    parse_feed,
)


BBC_RSS = b"""<?xml version="1.0" encoding="UTF-8"?>
<rss version="2.0"><channel>
<item>
<title>Older discovery</title>
<link>https://example.com/older</link>
<pubDate>Tue, 29 Dec 2026 09:00:00 GMT</pubDate>
<description>Old summary</description>
</item>
<item>
<title>New UK science discovery</title>
<link>https://example.com/new</link>
<pubDate>Wed, 30 Dec 2026 10:00:00 GMT</pubDate>
<description>&lt;p&gt;Fresh &lt;b&gt;science&lt;/b&gt; result.&lt;/p&gt;</description>
</item>
</channel></rss>
"""

NATURE_RSS1 = b"""<?xml version="1.0" encoding="UTF-8"?>
<rdf:RDF xmlns:rdf="http://www.w3.org/1999/02/22-rdf-syntax-ns#"
 xmlns:dc="http://purl.org/dc/elements/1.1/"
 xmlns="http://purl.org/rss/1.0/">
<channel rdf:about="https://www.nature.com/nature.rss"></channel>
<item rdf:about="https://www.nature.com/articles/123">
<title>Nature research paper</title>
<link>https://www.nature.com/articles/123</link>
<dc:date>2026-12-30T11:00:00Z</dc:date>
<description>Journal summary</description>
</item>
</rdf:RDF>
"""

ARXIV_ATOM = b"""<?xml version="1.0" encoding="UTF-8"?>
<feed xmlns="http://www.w3.org/2005/Atom"
 xmlns:arxiv="http://arxiv.org/schemas/atom">
<entry>
<title>Robot learning paper</title>
<id>http://arxiv.org/abs/2612.00001v1</id>
<published>2026-12-30T12:00:00Z</published>
<updated>2026-12-30T12:30:00Z</updated>
<summary>We present a new robot policy.</summary>
<link href="https://arxiv.org/pdf/2612.00001" rel="related"/>
<link href="https://arxiv.org/abs/2612.00001v1" rel="alternate"/>
<category term="cs.RO"/>
<category term="cs.LG"/>
</entry>
</feed>
"""


class NewsFeedTest(unittest.TestCase):
    def test_parse_bbc_rss_sort_and_clean_html(self):
        items = parse_feed(BBC_RSS, 'BBC Science', 'news')
        self.assertEqual(len(items), 2)
        self.assertEqual(
            items[0]['title'],
            'New UK science discovery',
        )
        self.assertEqual(
            items[0]['summary'],
            'Fresh science result.',
        )
        self.assertEqual(
            items[0]['published'],
            '2026-12-30T10:00:00+00:00',
        )
        self.assertEqual(items[1]['title'], 'Older discovery')

    def test_parse_nature_rss1_and_arxiv_atom(self):
        nature = parse_feed(NATURE_RSS1, 'Nature', 'news')
        self.assertEqual(len(nature), 1)
        self.assertEqual(nature[0]['title'], 'Nature research paper')
        self.assertEqual(
            nature[0]['published'],
            '2026-12-30T11:00:00+00:00',
        )
        papers = parse_feed(ARXIV_ATOM, 'arXiv', 'paper')
        self.assertEqual(len(papers), 1)
        self.assertEqual(papers[0]['link'], 'https://arxiv.org/abs/2612.00001v1')
        self.assertEqual(papers[0]['categories'], ['cs.RO', 'cs.LG'])

    def test_arxiv_categories_and_query_url(self):
        categories = normalize_arxiv_categories([
            'cs.R0',
            'CS.DS',
            'cs.LG',
            'quant-ph',
            'astro-ph.GA',
            'cs.RO',
        ])
        self.assertEqual(
            categories,
            ['cs.RO', 'cs.DS', 'cs.LG', 'quant-ph', 'astro-ph.GA'],
        )
        url = build_arxiv_query_url(categories, max_results=7)
        query = urllib.parse.parse_qs(
            urllib.parse.urlparse(url).query
        )
        self.assertEqual(
            query['search_query'][0],
            'cat:cs.RO OR cat:cs.DS OR cat:cs.LG OR '
            'cat:quant-ph OR cat:astro-ph.GA',
        )
        self.assertEqual(query['sortBy'][0], 'submittedDate')
        self.assertEqual(query['max_results'][0], '7')


if __name__ == '__main__':
    unittest.main()
